# Repository Guidelines

## Project Structure & Module Organization
- Vehicle firmware lives in `ArduCopter/`, `ArduPlane/`, `Rover/`, `ArduSub/`, `AntennaTracker/`, and `Blimp/`.
- Shared libraries are under `libraries/` (most core flight logic is reused from here).
- Build tooling and scripts are in `Tools/` (notably `Tools/autotest/` and `Tools/scripts/`).
- Build outputs are generated under `build/<board>/` (don’t edit manually).
- Waf build definitions are in `wscript` files; submodules are in `modules/`.
- Documentation is in `BUILD.md` and `docs/`.

## Build, Test, and Development Commands
- Configure once per board: `./waf configure --board <board>` (e.g., `./waf configure --board sitl`).
- Build a vehicle: `./waf copter`, `./waf plane`, `./waf rover`, `./waf sub`, `./waf antennatracker`, `./waf AP_Periph`.
- List options: `./waf list_boards` and `./waf list`.
- Run tests: `./waf check` (relevant tests) or `./waf check-all` (all tests).
- Build a single target: `./waf --targets bin/arducopter` or `./waf --targets tests/test_math`.
- Docker workflow (optional): `docker build --rm -t ardupilot-dev .` then `docker run --rm -it -v $PWD:/ardupilot ardupilot-dev ./waf <cmd>`.

## Coding Style & Naming Conventions
- C/C++ formatting follows AStyle with Linux style, 4-space indentation, and mandatory braces (see `Tools/CodeStyle/astylerc`).
- Check formatting with `./Tools/scripts/run_astyle.py --dry-run` or format specific files via `./Tools/CodeStyle/ardupilot-astyle.sh <files>`.
- Preserve existing naming patterns in each module; place new build rules in the nearest `wscript`.

## Testing Guidelines
- Unit tests are gtest-based under `tests/` and `libraries/*/tests/`.
- Use `./waf --targets tests/<test_name>` for focused test builds, or `./waf check` for a broader run.
- SITL/autotest scenarios live in `Tools/autotest/`; run them only if your environment supports the simulator.

## Commit & Pull Request Guidelines
- Recent commits are short, single-line summaries (some in Chinese); there is no strict conventional-commit format.
- Use concise messages that name the subsystem or vehicle when relevant (e.g., “Copter: fix …”).
- PRs should include a clear description, target vehicle/board, and tests run (e.g., `./waf check` or SITL notes). Link related issues and call out breaking or hardware-specific changes.

## Safety & Configuration Notes
- Do not run `./waf` with `sudo`.
- Keep submodules in sync (`git clone --recursive` for new checkouts).

# Answer Language
- All code comments, documentation, and commit messages should be in Chinese.

# Work Introduction（重点阅读）
- 我在/home/ckkkkk/ardupilot/libraries/AP_Fly_Wheel_Leg目录下工作，主要设计了一个四旋翼飞行轮腿式机器人，且我的轮腿式机器人是采用五连杆来实现的，但是我现在还没有实现完全，需要你帮我进行实现。我的轮腿机器人是采用了两个PWM舵机来控制的，每个舵机负责控制一个连杆的运动（连着身体的那两根），剩下的两根依靠五连杆的约束来实现，我的两个轮子是也是采用pwm来进行控制，所有的pwm相关的接口都可以从ardupilot中找到，直接调用，不要自己去写。为我搭好整体的框架。
-每次完成一次修改以后，用 ./waf copter 来进行编译，检查是否有错误。错误的话就进行修改直至编译通过。
