# kilo-hud

A Claude Code mod: a panel beside the chat with the overall progress. It shows
the goal and the "What's next" list of `plans/steady-kilo.md`, and how Kilo is:
whether he answers on the network, his build against the repository's, his mode
and battery.

It loads by itself in a session started in this repository, because it lies in
the project's `.claude/skills/`. It reads the plan and runs the `kilo` command
of the main checkout, also when the session works in a worktree.

- `/hud`: open the panel. `/hud close`: close it.
- `/kilo`: take a full reading of how he is, as text.
- `/kilo up`: tell Claude that Kilo is powered on with the network cable in (starts a turn).
- `/kilo down`: tell Claude that Kilo is off or unplugged.

While the panel is open the plan is read every 3 s, so an edit of that file
updates it, and every 20 s Kilo is looked for by name (`kilo find`), which opens
no connection and does not wake him from light sleep; the status line then says
what was found. The full reading (`kilo status --host`) connects, so it is taken
only when Kilo appears and on `/kilo` and `/kilo up`.
