# templates/

Files copied into every new workspace by `make user NAME=<name>`:

| File | Becomes |
|------|---------|
| `example.cpp` | `users/<name>/src/example.cpp`: moves the arm to the zero position |
| `user_README.md` | `users/<name>/README.md`: welcome text plus a "My project" section (`__NAME__` is replaced with the user's name) |

Editing these only affects workspaces created **after** the edit.
