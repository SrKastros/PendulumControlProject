"""The task in Isaac Lab, for thousands of robots on a GPU.

It runs without Isaac Sim on Newton with the MuJoCo-Warp solver, the default of Isaac Lab 3, and
with PhysX if Isaac Sim is installed. Two ways to train:

    pendulum-lab train --sim isaac --device cuda:0
    isaaclab train --rl_library rsl_rl --task Pendulum-Tracking-Direct \
        --external_callback pendulum_lab.isaac_env.register physics=isaacsim_physx

``pendulum-lab export`` turns a checkpoint of the second way into a policy file.
"""

import sys

import gymnasium as gym
import isaaclab.sim as sim_utils
import torch
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass
from isaaclab_isaacsim.physics import PhysxCfg
from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from isaaclab_tasks.utils import PresetCfg

from .robot import MODES, PERIOD, SUBSTEPS, USD, repository
from .task import OBSERVATIONS, PRIVILEGED, TaskConfig, TrackingTask
from .train import ppo_config

TASK = "Pendulum-Tracking-Direct"
"""Name of the task in Isaac Lab."""


@configclass
class PhysicsCfg(PresetCfg):
    """Physics engines that the task can use; choose with ``physics=NAME``."""

    newton_mjwarp: NewtonCfg = NewtonCfg(
        solver_cfg=MJWarpSolverCfg(njmax=5, nconmax=3, integrator="implicitfast"), num_substeps=1
    )
    isaacsim_physx: PhysxCfg = PhysxCfg()
    default: NewtonCfg = newton_mjwarp


def robot_cfg() -> ArticulationCfg:
    """Returns the robot. Its joints only pass on the torques that the task computes."""
    return ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(usd_path=str(repository() / USD)),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.3), joint_pos={"shoulder": 0.0, "elbow": 0.0}
        ),
        actuators={
            "links": ImplicitActuatorCfg(
                joint_names_expr=["shoulder", "elbow"],
                joint_effort_limit=10.0,
                stiffness=0.0,
                damping=0.0,
            )
        },
    )


@configclass
class PendulumSceneCfg(InteractiveSceneCfg):
    """Robots that hang free in the air; nothing collides."""

    robot: ArticulationCfg = robot_cfg()


@configclass
class PendulumEnvCfg(DirectRLEnvCfg):
    """Settings of Isaac Lab around the task. The task itself is in ``task``."""

    decimation = SUBSTEPS
    episode_length_s = TaskConfig().episode_length
    action_space = 2
    observation_space = OBSERVATIONS
    state_space = OBSERVATIONS + PRIVILEGED
    sim: SimulationCfg = SimulationCfg(
        dt=PERIOD / SUBSTEPS, render_interval=SUBSTEPS, physics=PhysicsCfg()
    )
    scene: PendulumSceneCfg = PendulumSceneCfg(num_envs=4096, env_spacing=1.0)
    mode: str = "torque"
    """Control mode of the commands: ``torque``, ``velocity`` or ``position``."""
    task: TaskConfig | None = None
    """Settings of the task; the default ones with ``mode`` if empty."""


class PendulumEnv(DirectRLEnv):
    """Robots in Isaac Lab. ``TrackingTask`` gives the torques, observations and rewards."""

    cfg: PendulumEnvCfg

    def __init__(self, cfg: PendulumEnvCfg, render_mode: str | None = None, **kwargs) -> None:
        """Creates the robots."""
        super().__init__(cfg, render_mode, **kwargs)
        self.robot = self.scene["robot"]
        self._joints, _ = self.robot.find_joints(["shoulder", "elbow"], preserve_order=True)
        self._joint_ids = torch.tensor(self._joints, dtype=torch.int32, device=self.device)
        self.task = TrackingTask(self.num_envs, self.device, cfg.task or TaskConfig(mode=cfg.mode))
        self._substep = 0
        self._reward = torch.zeros(self.num_envs, device=self.device)
        self._vary()

    def _vary(self) -> None:
        """Gives every robot its own masses."""
        bodies, _ = self.robot.find_bodies(["upper", "lower"], preserve_order=True)
        factor = self.task.mass
        mass = self.robot.data.body_mass.torch[:, bodies].clone()
        inertia = self.robot.data.body_inertia.torch[:, bodies].clone()
        ids = torch.tensor(bodies, dtype=torch.int32, device=self.device)
        # The inertia contains the drive, which does not change with the mass of a link. The
        # difference is small and lies inside the range of the random factors.
        self.robot.set_masses_index(masses=mass * factor, body_ids=ids)
        self.robot.set_inertias_index(inertias=inertia * factor.unsqueeze(-1), body_ids=ids)

    def state(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Returns the absolute angles [rad] and speeds [rad/s] of all links."""
        data = self.robot.data
        return (
            data.joint_pos.torch[:, self._joints].cumsum(dim=1),
            data.joint_vel.torch[:, self._joints].cumsum(dim=1),
        )

    def apply(self, torque: torch.Tensor, rate: torch.Tensor) -> None:
        """Applies the torques of the drives and their friction for one physics step."""
        links = torque + self.task.friction_torque(rate)
        # Both motors sit in the base: the elbow of the model is relative to the upper link, so
        # its reaction, the torque of motor 2, also has to go through the shoulder.
        joints = torch.stack((links.sum(dim=1), links[:, 1]), dim=1)
        self.robot.actuators.target_command.set_effort_index(
            value=joints, joint_ids=self._joint_ids
        )

    def place(self, robots: torch.Tensor, angle: torch.Tensor, rate: torch.Tensor) -> None:
        """Places the links of some robots at absolute angles [rad] and speeds [rad/s]."""
        ids = robots.to(torch.int32)
        position = torch.stack((angle[:, 0], angle[:, 1] - angle[:, 0]), dim=1)
        velocity = torch.stack((rate[:, 0], rate[:, 1] - rate[:, 0]), dim=1)
        self.robot.write_joint_position_to_sim_index(
            position=position, joint_ids=self._joint_ids, env_ids=ids
        )
        self.robot.write_joint_velocity_to_sim_index(
            velocity=velocity, joint_ids=self._joint_ids, env_ids=ids
        )

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self.task.command(actions)
        self._substep = 0

    def _apply_action(self) -> None:
        angle, rate = self.state()
        self.apply(self.task.torque(self._substep, angle, rate), rate)
        self._substep += 1

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        self._reward, lost = self.task.advance(*self.state())
        error = self.task.tracking_error().abs().mean(dim=0) * 180.0 / torch.pi
        self.extras["log"] = {
            "/upper_error_deg": error[0],
            "/lower_error_deg": error[1],
            "/lost": lost.float().mean(),
        }
        return lost, (self.episode_length_buf >= self.max_episode_length) & ~lost

    def _get_rewards(self) -> torch.Tensor:
        return self._reward

    def _reset_idx(self, env_ids: torch.Tensor) -> None:
        super()._reset_idx(env_ids)
        robots = torch.as_tensor(env_ids, device=self.device).long()
        self.place(robots, *self.task.reset(robots))

    def _get_observations(self) -> dict:
        return self.task.observe(*self.state())


@configclass
class PendulumRunnerCfg(RslRlOnPolicyRunnerCfg):
    """Settings of ``pendulum_lab.train`` in the form that ``isaaclab train`` expects."""

    num_steps_per_env = ppo_config()["num_steps_per_env"]
    max_iterations = 600
    save_interval = ppo_config()["save_interval"]
    experiment_name = "pendulum_tracking"
    obs_groups = ppo_config()["obs_groups"]
    actor = RslRlMLPModelCfg(
        hidden_dims=ppo_config()["actor"]["hidden_dims"],
        activation=ppo_config()["actor"]["activation"],
        obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
            init_std=ppo_config()["actor"]["distribution_cfg"]["init_std"]
        ),
    )
    critic = RslRlMLPModelCfg(
        hidden_dims=ppo_config()["critic"]["hidden_dims"],
        activation=ppo_config()["critic"]["activation"],
        obs_normalization=True,
    )
    algorithm = RslRlPpoAlgorithmCfg(
        **{key: value for key, value in ppo_config()["algorithm"].items() if key != "class_name"}
    )


def register() -> list[str]:
    """Registers the task. ``isaaclab train --external_callback`` calls it."""
    if TASK not in gym.registry:
        gym.register(
            id=TASK,
            entry_point=f"{__name__}:PendulumEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}:PendulumEnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}:PendulumRunnerCfg",
                "default_agent": "rsl_rl",
            },
        )
    arguments = sys.argv[1:]
    if "--external_callback" in arguments:
        at = arguments.index("--external_callback")
        del arguments[at : at + 2]
    return arguments


def make_isaac_env(robots: int, config: TaskConfig, device: str, seed: int, view: bool = False):
    """Starts Isaac Lab and creates the environment with the interface of RSL-RL.

    Args:
        robots: Number of robots.
        config: Settings of the task.
        device: Device of physics and tensors.
        seed: Seed of the simulator.
        view: Show the robots in a window.
    """
    from isaaclab.app import launch_simulation
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    if config.mode not in MODES:
        raise ValueError(f"unknown mode {config.mode}")
    cfg = PendulumEnvCfg(task=config, mode=config.mode, seed=seed)
    cfg.sim.physics = cfg.sim.physics.default
    cfg.sim.device = device
    cfg.scene.num_envs = robots
    cfg.episode_length_s = config.episode_length
    session = launch_simulation(cfg, {"device": device, "visualizer": ["newton"] if view else None})
    session.__enter__()
    env = RslRlVecEnvWrapper(PendulumEnv(cfg))
    close = env.close

    def close_all() -> None:
        close()
        session.__exit__(None, None, None)

    env.close = close_all
    return env
