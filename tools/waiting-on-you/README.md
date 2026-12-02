# waiting-on-you

A mod for Claude Code: a pane beside the chat that keeps Claude's open
questions for the owner, and the jobs only the owner can do by hand, in one
numbered list. Claude adds an item when it asks something and carries on, and
removes it when it is answered. The list is kept per project folder and
survives a restart.

- `/waiting` opens the pane.
- Load it with `claude --plugin-dir tools/waiting-on-you`.
