# Third-party skills

Unmodified copies, taken on 24 December 2026. Where the original folder had no licence file, the licence of its repository was added. Each link points to the exact commit.

| Skill | Source | Licence |
| --- | --- | --- |
| `cad` | [earthtojake/text-to-cad](https://github.com/earthtojake/text-to-cad/tree/505e299a1bfe506a31c20a655f677c1bed951533/skills/cad) | MIT |
| `robot-simulation` | [earthtojake/text-to-cad](https://github.com/earthtojake/text-to-cad/tree/505e299a1bfe506a31c20a655f677c1bed951533/skills/robot-simulation) | MIT |
| `kicad` | [aklofas/kicad-happy](https://github.com/aklofas/kicad-happy/tree/84dd153ff6bb4f9489d8d2d1876bdc94b338bda1/skills/kicad) | MIT |
| `machine-element-sizing` | [baratilab/mechanical-engineering-skills](https://github.com/baratilab/mechanical-engineering-skills/tree/119b1a946e2ea43784f5d045057b59757a1a7dd1/skills/machine-element-sizing) | MIT |
| `design-review-package` | [baratilab/mechanical-engineering-skills](https://github.com/baratilab/mechanical-engineering-skills/tree/119b1a946e2ea43784f5d045057b59757a1a7dd1/skills/design-review-package) | MIT |
| `modern-cpp` | [trailofbits/skills](https://github.com/trailofbits/skills/tree/c8b882174a4a67ef0ff56ea9eb1f02fd62e764e5/plugins/modern-cpp/skills/modern-cpp) | CC BY-SA 4.0 |
| `cpp-unit-testing` | [sentenz/skills](https://github.com/sentenz/skills/tree/a2a3f1668395046c2962ef5952a5691f7a9297b0/skills/cpp-unit-testing) | Apache 2.0 |
| `cpp-api-documentation` | [sentenz/skills](https://github.com/sentenz/skills/tree/a2a3f1668395046c2962ef5952a5691f7a9297b0/skills/cpp-api-documentation) | Apache 2.0 |
| `github-actions-hardening` | [sentenz/skills](https://github.com/sentenz/skills/tree/a2a3f1668395046c2962ef5952a5691f7a9297b0/skills/github-actions-hardening) | MIT |
| `physical-safety-protocol` | [arpitg1304/robotics-agent-skills](https://github.com/arpitg1304/robotics-agent-skills/tree/86d468d0e157e4adba26fa8dac37436038d41e41/skills/physical-safety-protocol) | Apache 2.0 |
| `sympy` | [k-dense-ai/scientific-agent-skills](https://github.com/k-dense-ai/scientific-agent-skills/tree/e4e38c16181e688f379e7fbe287a9fae882b447d/skills/sympy) | MIT |
| `handoff` | [mattpocock/skills](https://github.com/mattpocock/skills/tree/688f28b1fffc493a91d0d92f4a41ec1a8a853194/skills/productivity/handoff) | MIT |
| `frontend-design` | [anthropics/skills](https://github.com/anthropics/skills/tree/719bc4d770751e89b8937629f83a2f87bcdef070/skills/frontend-design) | Apache 2.0 |

## Notes

- The three `pendulum-*` skills were written for this project and are not third-party.
- `cad` and `robot-simulation` install a separate `cad` program. By default it sends anonymous usage statistics and crash reports, and updates itself. `.claude/settings.json` turns the statistics off for Claude Code sessions in this repository. To turn off both everywhere, run `cad telemetry off` and `cad update auto off`.
- `kicad` was added without its companion `datasheets` skill, so its deep review step that reads datasheet manifests will not run.
