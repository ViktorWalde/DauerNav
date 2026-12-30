## Summary

<!-- Describe what changed and why. -->

## Engineering & Modularity Checklist

- [ ] All files, symbols, comments, logs, and documentation are in technical English.
- [ ] Layer boundaries preserved (`dauernav_core` has zero ROS 2 / Gazebo / CAN includes; zero `dauercollect/` includes).
- [ ] Critical files have a single cohesive responsibility; orchestrators coordinate at most two responsibilities.
- [ ] Extension points follow Open/Closed Principle (OCP) and Dependency Inversion where applicable.
- [ ] Zero duplicated production code blocks (DRY).
- [ ] `docs/MODULE_MAP.md` (catalog and Mermaid graphs) updated for any added, renamed, split, or removed files.
- [ ] `./ci/run-local.sh pr` passed locally (`static`, `build-test`, `asan`).
