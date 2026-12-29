# How to pause and resume

Written for the owner. All commands are for PowerShell.

**Short version**
1. Open VS Code and start Claude.
2. Paste the message from section 2.
3. Claude checks what is really finished before starting anything.

## What survives a shutdown

| Thing | Survives? |
|---|---|
| Everything committed in Git | Yes |
| Files that agents have saved but not committed | Yes, on disk in `C:\dev\F22_worktrees`. They may be half finished |
| Running agents | **No.** They stop, and they do not restart by themselves, not even after your usage limit resets |
| The conversation with Claude | Normally yes, saved on this laptop. Old ones can be cleaned up automatically |
| Temporary pictures and downloaded references (about 2 GB, under `$env:TEMP\claude`) | **Maybe not.** Windows or a clean-up can remove them. The simulator does not need them |
| The project, if this laptop breaks | **No.** There is no backup yet (section 6) |

## 1. Before you pause

If you have time:
1. Tell Claude: `I need to pause. Let the agents reach a safe point, then update the status files.`
2. Wait for the answer, then close everything.

If you have no time or no usage left, just shut down. You lose only what an agent was doing at that moment, not its saved files.

## 2. Reopen the project

Open the old conversation from the list of past conversations in the Claude panel, or with `claude --resume` in a terminal.

**If the old conversation is gone**, start a new one. The project can be continued from its files alone:
```powershell
cd C:\dev\F22_simulator
claude
```

**Then paste this in either case.** It restores the orchestrator's knowledge:

> You are the lead architect and orchestrator of my flight simulator in C:\dev\F22_simulator. Read CLAUDE.md, RESUME_INSTRUCTIONS.md, CURRENT_SESSION.md, PROJECT_STATUS.md, TASKS.md, AGENT_LOG.md and docs\AGENT_RESPONSIBILITIES.md. Then do section 3 of RESUME_INSTRUCTIONS.md: check with Git and tests what is really finished. The status files may be out of date. Do not start agents, merge, commit, reset or delete anything yet. Tell me what is finished, what is half finished and what you suggest next.

## 3. Check what was really completed

Claude should do this first. You can do it too; none of these commands changes project files.

```powershell
cd C:\dev\F22_simulator
git status
git log --oneline --first-parent -10
git worktree list
git branch --no-merged main
foreach ($n in 'aero','flcs','cockpit','exterior') { "=== $n"; git -C C:\dev\F22_worktrees\$n log --oneline -3; git -C C:\dev\F22_worktrees\$n status --short }
```

| You see | It means |
|---|---|
| Branch not listed by `git branch --no-merged main` | Its commits are in `main` |
| Branch listed there | Work exists that is not in `main` |
| Lines under a folder name starting with `M` or `??` | Saved but uncommitted work. **Keep it** |
| "You have unmerged paths" in `git status` | A merge was interrupted. Do not reset it; ask Claude to look |

Then test each folder that matters, for example:
```powershell
cd C:\dev\F22_worktrees\flcs
uv run pytest
uv run ruff check
```

A piece of work is finished only if **all** of these are true:
- its folder has no uncommitted changes
- its tests and style check pass
- its list in [AGENT_LOG.md](AGENT_LOG.md) is done, checked in the code and not only in a commit message
- an independent reviewer has no open serious finding
- it is merged, and the tests passed again on `main`

## 4. Restart agents

Agents never restart by themselves. Ask Claude to do one of these for each unfinished piece:

**A. Continue the old agent.** This is possible only from the original conversation, using the ID in [AGENT_LOG.md](AGENT_LOG.md). It worked after a usage reset, and on 24 December 2026 also after the session had been closed and reopened.

**B. Start a replacement.** This always works:

> Start a replacement for the [name] agent in AGENT_LOG.md. Give it the common brief from docs\AGENT_RESPONSIBILITIES.md and its "Current job" list. It must use the existing folder and branch. First it reads git log and git diff, including uncommitted changes, and works out which points are already done. It must not discard or repeat finished work.

Start at most three, because of the laptop's memory. Suggested order:
1. Aerodynamics, flight control and cockpit, only where unfinished
2. Reviewers for what they deliver
3. HUD agent, after the cockpit is merged
4. Independent test pilot, after everything is connected

## 5. Avoid duplicate work

- One agent per branch and folder. Before starting a replacement, make sure that the old one is not running. Ask Claude to list its agents.
- Do not open two Claude conversations that both work on this project.
- Agents edit only the folders they own ([AGENT_RESPONSIBILITIES.md](docs/AGENT_RESPONSIBILITIES.md), section 2).
- Only the orchestrator merges, one branch at a time, in the order in [TASKS.md](TASKS.md).
- Update [TASKS.md](TASKS.md) and [AGENT_LOG.md](AGENT_LOG.md) after every merge and before every pause.

## 6. Make a safe checkpoint yourself

**Save the four status files.** `git add` with names takes only these files:
```powershell
cd C:\dev\F22_simulator
git status
git add PROJECT_STATUS.md TASKS.md AGENT_LOG.md RESUME_INSTRUCTIONS.md
git commit -m "Add project status and recovery documents"
```

**Save an agent's unfinished work.** Do this only when that agent is not running. It stays on the agent's own branch and does not affect `main`:
```powershell
cd C:\dev\F22_worktrees\flcs      # or aero, cockpit
git status                        # look at the list first
git add -A
git commit -m "WIP: unfinished work saved before a pause"
```

**Make a backup.** A bundle is one file holding every branch and commit, but not uncommitted work. Put it on a USB stick; change `E:` to its letter:
```powershell
cd C:\dev\F22_simulator
git bundle create E:\F22_backup.bundle --all
git bundle verify E:\F22_backup.bundle
```
To restore it: `git clone -b main E:\F22_backup.bundle C:\dev\F22_restored`. Other branches then appear as `origin/m4-flcs` and so on.

**Avoid these unless you are certain**, because they can destroy unsaved work: `git reset --hard`, `git checkout -- .`, `git restore .`, `git clean`, `git stash drop`, `git worktree remove --force`, `git branch -D`, and deleting a worktree folder in File Explorer.

The public copy on GitHub has a single starting commit. The full history exists only on the owner's laptop.

## 7. Check that the simulator still works

```powershell
cd C:\dev\F22_simulator
uv sync
uv run pytest                          # 1302 tests passed at 9ed4e6c
uv run f22sim                          # Esc quits; the controls are in README.md
uv run python -m f22sim.render.demo    # scripted flight
```
