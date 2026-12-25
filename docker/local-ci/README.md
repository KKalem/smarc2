# Local (self-hosted, containerised) CI for smarc2

Pilot: `smarc2-humble` runs on this host inside Docker, triggered by real
GitHub Actions push/PR events — not `act`, and not a GitHub-hosted VM.

## How it works

1. **Runner** — a self-hosted `actions/runner` on this host, labelled
   `self-hosted, smarc2, humble`, run as a systemd `--user` service by
   `setup-runner.sh`. It picks up jobs whose `runs-on:` matches.
2. **Image** — `smarc2/ci-runner:humble` built from
   [`Dockerfile`](./Dockerfile) (ubuntu 22.04 + ROS 2 Humble, tmux,
   mosquitto, git, pytest…). The `prepare-image` job builds it on every
   run; Docker's layer cache makes that a no-op unless the Dockerfile
   changes. No repo code is baked in.
3. **Job** — `.github/workflows/smarc2-humble-local.yaml` runs in the
   image (`container:`). `actions/checkout` shallow-clones
   (`fetch-depth: 1`) into `colcon_ws/src/<repo>`; base submodules are
   fetched with `--depth 1`. The test steps are the hosted workflow's:
   rosdep, `colcon build`, tmux-logged `waraps_officer` pytest files,
   and the `str_json_mqtt_bridge` live test. The container (and its
   filesystem) is discarded after the job.

`smarc2-humble.yaml` (hosted) is untouched and still runs. Both fire on
the same push/PR during the pilot; remove the hosted one once the
local run has been green on a real PR.

## Setup (once)

```bash
# 1. Generate a registration token (valid ~1 hour) in the GitHub UI:
#    Repo > Settings > Actions > Runners > Add self-hosted runner
#    > Linux / ARM / Docker.  This host's gh token cannot mint one (403).
#
# 2. Register + start the runner:
./docker/local-ci/setup-runner.sh <token>
systemctl --user status smarc2-runner.service
```

Enable lingering once so the runner survives logout:
`sudo loginctl enable-linger $USER`.

## Testing on an existing PR

Rebase the PR branch onto the latest `humble` (which contains this
workflow), push, and watch the **SMaRC2 Base on Humble (local)** run.
First-time-contributor approval is already enforced repo-wide, so
untrusted fork code does not run on this host.

## Troubleshooting

- Job stuck queued: runner offline — check
  `systemctl --user status smarc2-runner.service` and the UI runner list.
- Image stale: `prepare-image` rebuilds every run; force with
  `docker build --no-cache -t smarc2/ci-runner:humble -f docker/local-ci/Dockerfile docker/local-ci`.
- Two runs colliding: the workflow has a `concurrency` group, and the
  single runner processes one job at a time.
