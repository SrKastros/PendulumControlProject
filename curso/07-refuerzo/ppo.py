"""PPO completo en un archivo, para leerlo. Aprende a mover el doble péndulo en MuJoCo.

    python curso/07-refuerzo/ppo.py                     # unos minutos en 4 núcleos
    python curso/07-refuerzo/demo.py --red mi_red.json  # ver lo que aprendió

Para entrenar en serio usa ``pendulum-lab train``: la misma idea con RSL-RL, más rápida y probada.
"""

import argparse
import time

import torch
from torch import nn

from pendulum_lab.mujoco_env import MujocoEnv
from pendulum_lab.policy import Policy

GAMMA, LAMBDA = 0.995, 0.98  # Cuánto importa el futuro, y cuánto se fía de lo vivido.
CLIP = 0.2  # Cuánto puede cambiar la probabilidad de una acción en una actualización.
STEPS = 32  # Periodos que vive cada robot entre dos actualizaciones.
EPOCHS, BATCHES = 5, 4
LEAST_SPREAD = 0.03  # Azar mínimo: por debajo, la política casi no puede cambiar.
TARGET_KL = 0.01  # Cambio deseado de la política; ajusta la velocidad de aprendizaje.


class Normalizer:
    """Media y desviación de las observaciones, para que todas ronden el 1."""

    def __init__(self, size):
        """Empieza sin datos."""
        self.count, self.mean, self.variance = 1e-4, torch.zeros(size), torch.ones(size)

    def update(self, x):
        """Añade un grupo de observaciones."""
        share = len(x) / (self.count + len(x))
        change = x.mean(0) - self.mean
        self.variance += share * (x.var(0) - self.variance) + share * (1 - share) * change**2
        self.mean += share * change
        self.count += len(x)

    def __call__(self, x):
        """Normaliza."""
        return (x - self.mean) / (self.variance.sqrt() + 1e-2)


def network(inputs, outputs, hidden):
    """Red de dos capas."""
    return nn.Sequential(
        nn.Linear(inputs, hidden),
        nn.ELU(),
        nn.Linear(hidden, hidden),
        nn.ELU(),
        nn.Linear(hidden, outputs),
    )


def advantages(rewards, values, ended):
    """GAE: cuánto mejor fue cada acción de lo que el crítico esperaba."""
    result, running = torch.zeros_like(rewards), torch.zeros_like(rewards[0])
    for k in reversed(range(len(rewards))):
        alive = 1.0 - ended[k]
        surprise = rewards[k] + GAMMA * values[k + 1] * alive - values[k]
        running = surprise + GAMMA * LAMBDA * alive * running
        result[k] = running
    return result


def train(robots=2048, updates=120, seed=1):
    """Entrena y devuelve la política."""
    torch.manual_seed(seed)
    env = MujocoEnv(robots)
    seen = env.get_observations()
    sizes = {name: seen[name].shape[1] for name in ("policy", "critic")}
    actor, critic = network(sizes["policy"], 2, 64), network(sizes["critic"], 1, 128)
    spread = nn.Parameter(torch.full((2,), 0.5).log())  # Cuánto prueba al azar.
    scale = {name: Normalizer(size) for name, size in sizes.items()}
    parameters = [*actor.parameters(), *critic.parameters(), spread]
    optimizer = torch.optim.Adam(parameters, lr=1e-3)
    begin = time.monotonic()

    def width():
        return spread.exp().clamp(min=LEAST_SPREAD)

    for update in range(updates):
        # 1. Vivir: todos los robots actúan con la política de ahora, más algo de azar.
        memory = {name: [] for name in ("policy", "critic", "action", "chance", "reward", "ended")}
        values = []
        with torch.no_grad():
            for _ in range(STEPS):
                for name, normalize in scale.items():
                    normalize.update(seen[name])
                    memory[name].append(normalize(seen[name]))
                choice = torch.distributions.Normal(actor(memory["policy"][-1]), width())
                action = choice.sample()
                value = critic(memory["critic"][-1]).squeeze(1)
                seen, reward, ended, extras = env.step(action)
                # Acabar por tiempo no es fallar: se suma lo que aún quedaba por ganar.
                reward = reward + GAMMA * value * extras["time_outs"]
                memory["action"].append(action)
                memory["chance"].append(choice.log_prob(action).sum(1))
                memory["reward"].append(reward)
                memory["ended"].append(ended.float())
                values.append(value)
            values.append(critic(scale["critic"](seen["critic"])).squeeze(1))
            old = {name: torch.stack(rows) for name, rows in memory.items()}
            values = torch.stack(values)
            gain = advantages(old["reward"], values, old["ended"])
            old["target"] = gain + values[:-1]
            old["gain"] = (gain - gain.mean()) / (gain.std() + 1e-8)
            old = {name: rows.flatten(0, 1) for name, rows in old.items()}
            old["mean"], old_spread = actor(old["policy"]), width().clone()

        # 2. Aprender: repetir las acciones que salieron mejor de lo esperado.
        for _ in range(EPOCHS):
            for batch in torch.randperm(STEPS * robots).chunk(BATCHES):
                mean = actor(old["policy"][batch])
                choice = torch.distributions.Normal(mean, width())
                ratio = (choice.log_prob(old["action"][batch]).sum(1) - old["chance"][batch]).exp()
                gain = old["gain"][batch]
                actor_loss = -torch.min(gain * ratio, gain * ratio.clamp(1 - CLIP, 1 + CLIP)).mean()
                guess = critic(old["critic"][batch]).squeeze(1)
                critic_loss = (guess - old["target"][batch]).square().mean()
                loss = actor_loss + critic_loss - 0.003 * choice.entropy().sum(1).mean()
                before = torch.distributions.Normal(old["mean"][batch], old_spread)
                with torch.no_grad():
                    change = torch.distributions.kl_divergence(before, choice).sum(1).mean()
                for group in optimizer.param_groups:
                    if change > 2 * TARGET_KL:
                        group["lr"] = max(1e-5, group["lr"] / 1.5)
                    elif change < TARGET_KL / 2:
                        group["lr"] = min(1e-2, group["lr"] * 1.5)
                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(parameters, 1.0)
                optimizer.step()

        if update % 10 == 0 or update == updates - 1:
            error = [f"{float(value):.2f}" for value in list(extras["log"].values())[:2]]
            print(
                f"{update:4}  error medio {error} grados  {time.monotonic() - begin:.0f} s",
                flush=True,
            )
    env.close()
    layers = [
        (layer.weight.detach(), layer.bias.detach()) for layer in actor if hasattr(layer, "weight")
    ]
    normal = scale["policy"]
    return Policy("torque", "elu", normal.mean, normal.variance.sqrt() + 1e-2, layers)


def main():
    """Entrena y guarda la red en el formato que lee el controlador ``rl`` de C++."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--robots", type=int, default=2048)
    parser.add_argument("--actualizaciones", type=int, default=120)
    parser.add_argument("--salida", default="mi_red.json")
    arguments = parser.parse_args()
    train(arguments.robots, arguments.actualizaciones).save(arguments.salida, "curso, capítulo 7")
    print("Red guardada en", arguments.salida)


if __name__ == "__main__":
    main()
