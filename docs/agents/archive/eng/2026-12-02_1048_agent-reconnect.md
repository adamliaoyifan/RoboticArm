# 2026-12-02 -- Agent reconnect timeout

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The CLI reconnect loop was Node's 250ms happy-eyeballs timer. This host has no IPv6 default route, and a direct connect to the Cursor API takes longer than 250ms, so each attempt was `ETIMEDOUT` and the session resumed again. The launcher now waits 10s and prefers IPv4. The session that was still on attempt 5 was stopped, along with its update download whose output file was already deleted. Codebase sync was also aborting on tracked binaries and reindexing; `.cursorindexingignore` keeps those files out of the sync.

## Pointers

- `.cursorindexingignore`
- `/home/adamliao/.local/share/cursor-agent/versions/2026.12.01-2cce722/cursor-agent`
