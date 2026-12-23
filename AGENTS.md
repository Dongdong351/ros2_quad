# AGENTS.md

Rules for AI (Codex, Claude) and people in this repo.
Keep this file short. To change a rule, change this file.

## Language

- Answer in the language the user writes in.
- When a rule here makes you suggest or stop something, tell the user why. Use their language. Keep it short.
- Shared files (this file, `docs/INTERFACES.md`, `docs/HARDWARE.md`): simple English. Short sentences. Tables.
- Control documents (`docs/DESIGN.md`, `docs/REQUIREMENTS.md`, `docs/ACCEPTANCE.md`) are in Korean. Translate them for the user when needed.
- Commit messages: Korean or English. One line.

## This repo

ROS 2 (Jazzy) software for the quad robot. Control, SLAM and navigation, vision and VLN are all here.

| File | What is in it |
|---|---|
| `README.md` | Install, build, run |
| `docs/ARCHITECTURE.md` | Whole system. Decisions (section 7). Open items (section 8) |
| `docs/INTERFACES.md` | Topics, services, TF between teams |
| `docs/HARDWARE.md` | Devices, ports, device names |
| `docs/ros2활용방침.md` | ROS 2 development policy (Korean) |
| `docs/DESIGN.md`, `docs/REQUIREMENTS.md`, `docs/ACCEPTANCE.md` | Control layer design, requirements, tests (Korean) |

## Owners

Each person is responsible for their own code.
You may change another person's package. Before you do, the AI tells the user: "This package belongs to ___." Commit that change separately.

| Package | Owner |
|---|---|
| `quad_core`, `quad_policy`, `quad_controller`, `quad_hardware`, `quad_sim`, `quad_power_bridge` | Dongwan (control) |
| `quad_slam`, `quad_navigation` (moved from `~/chung/ros2_ws` on 2026-12-22). LiDAR and IMU drivers (coming later) | Chungmin (SLAM, SW) |
| `quad_camera` (RealSense launch and compressed relay, moved from `~/yuil_dog_camera_ws` on 2026-12-23). Person tracking, gesture, VLN (coming later) | Tuan (VLN, vision) |
| `quad_msgs`, `quad_description`, `quad_bringup` | Shared. If you change them, tell the other owners |
| `dashboard/` (test web dashboard, not a ROS package) | Chungmin |

When you add a new package, add a row here.

## Git habits

The worst case: code stays hidden for weeks, then comes as one huge commit. It is hard to merge.
So the AI takes care of git work early.

- Branch: one branch per person if possible (`dongwan`, `chungmin`, `tuan`). Not required. When a feature works, merge it into `main`. Pull requests and reviews are not required.
- At the start of work, the AI checks `git status` and the last push. If there are many uncommitted changes, it suggests commit and push first.
- When one thing works: commit, then push to your own branch. On your own branch the AI may do this without asking.
- At the end of the day: push to your own branch, even if the work is not finished. Your own branch may be broken.
- If your branch is more than 1 week behind `main`, the AI suggests merging.
- Add files by name. Do not use `git add -A` or `git add .`. Check `git status` before you commit.

Merge into `main`:

```bash
git switch main && git pull
git merge <your-branch>     # conflict in another person's file: stop and ask that owner
colcon build                # build fails: do not push to main
git push
git switch <your-branch> && git merge main
```

## Do not

Mistakes that break only your own code are OK. These break other people's work. Do not do them.

- On `main`: `push --force`, `reset --hard`, rebase. Do not delete another person's branch.
- Do not push to `main` when the build fails.
- Do not commit big files or recorded data: rosbags, maps, point clouds, trained weights, datasets, videos. Ask a person before you commit a file over 5 MB. (Exception: the policy model in `models/`.) The blocked list is in `.gitignore`.
- Do not commit secrets: passwords, tokens, key files, `.env`.
- AI on the Jetson: if the person working with you cannot see the real robot with their own eyes (for example, remote work), read only (ssh, `ls`, `cat`). No build, launch, scripts, install, delete or config change. A person does these.

## ROS 2 rules

Full policy: `docs/ros2활용방침.md`. These are the rules AI often misses.

- Look for a standard package and a standard message first. Before you write your own, tell the user why the existing one does not work.
- Do not copy an external package's source into this repo to change it. Install it with apt, or use the original repo at a fixed version.
- If you add or change a topic, service, message or TF: update `docs/INTERFACES.md` in the same commit. Tell the owners who use it.
- Do not guess hardware facts: ports, IP addresses, device names, limits. If it is not in `docs/HARDWARE.md`, ask a person.
- Names: new packages and topics start with `quad`. Frames follow REP-103 and REP-105. Joint names and order are in `docs/INTERFACES.md`.
- Each package has its own `launch/` folder. `quad_bringup` starts the whole robot by including them.

## Build and check

- Follow `README.md` for commands.
- Before you say "done", build and test the packages you changed: `colcon build --packages-up-to <pkg>`, `colcon test --packages-select <pkg>`. If it fails, show the output as it is.
- When a decision changes, add one row to the table in section 7 of `docs/ARCHITECTURE.md`: date, decision, reason.

## Writing documents

Short sentences. Use tables. If something is not decided, write "TBD". Do not fill it with a guess.
