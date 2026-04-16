# lbc-et

Project: **Control of quadrotor under payload uncertainty**

This repository now includes a minimal payload-robust altitude controller:

- `PayloadAwareController` (`quadrotor_control.py`) uses PD altitude tracking
  and online mass estimation to adapt to unknown payload changes.
- `test_quadrotor_control.py` provides focused unit tests for hover behavior,
  mass adaptation, and input validation.

Run tests:

```bash
python -m unittest -v
```
