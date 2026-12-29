# robotics/tests

pytest suite for the robotics library (run from `robotics/`:

```bash
pytest                 # everything
pytest tests/unit      # fast unit tests
pytest tests/simulation -v
```

| Folder | Coverage |
| --- | --- |
| `unit/` | kinematics, dynamics, navigation, control in isolation |
| `integration/` | kinematics<->dynamics consistency, navigation->control pipeline, sensor fusion vs odometry |
| `simulation/` | closed-loop motion and planning simulations |

All tests are seeded (`numpy.random.default_rng`) and deterministic.
