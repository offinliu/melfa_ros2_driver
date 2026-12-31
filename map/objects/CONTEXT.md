# Object cards - the nouns, by cluster

Pick the cluster your question belongs to, open its `_index.md` (one line per card with universe and status), then the card.

| Cluster | Ask it about |
|---|---|
| [robot-model](robot-model/_index.md) | which models exist, their geometry, joints, meshes, start poses, tools and cell environments |
| [hardware](hardware/_index.md) | how ros2_control talks to a real robot: hardware interface, GPIO layout, UDP protocol, IO parameters |
| [controllers](controllers/_index.md) | what runs in the controller manager: controller configs, the GPIO controller, its limits and messages |
| [bringup](bringup/_index.md) | how robots and cells are started: launch files, cell files, argument rules |
| [moveit](moveit/_index.md) | motion planning and servoing per model |
| [simulation](simulation/_index.md) | how a robot runs in Gazebo |

Cards are shaped by `../_meta/schema.md` and start as copies of `../_templates/object.md`. Rebuild the indexes after adding or changing cards: `python3 map/_tools/index.py` from the repository root.
