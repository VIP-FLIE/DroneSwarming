# Agent Instructions

- Read [Contributing](CONTRIBUTING.md) before changing project files.
- Read [coding-standards](skills/coding-standards/SKILL.md) before writing or editing code.
- Read [docs-writing](skills/docs-writing/SKILL.md) before writing or editing documentation.
- Follow the local validation requirements in [Repository Rules](docs/REPOSITORY_RULES.md).
- On the GPS rebuild, use [the rebuild plan](docs/implementation/GPS-SWARM-REBUILD.md) and [agent handoffs](docs/implementation/agents/README.md) for scope, file ownership, and local integration.
- Keep rebuild work local. Pushes and pull requests require explicit user authorization.
- Qualify one vehicle application instance over ROS 2/PX4 DDS. Exclude MAVLink and PX4 mission upload or execution from the application and its build, launch, and qualification paths.
