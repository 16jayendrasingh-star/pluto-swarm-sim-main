#!/usr/bin/env python3
"""SessionStart hook: remind the agent of active pluto-safety guardrails."""

import json


def main() -> None:
    msg = (
        "[pluto-safety] Active guardrails: confidential repo (push only to origin), "
        "never arm/fly drones, back up edited files as <file>.bak_<tag>_<HHMMSS>, "
        "and update CLAUDE.md + docs/claude/HISTORY.md after code/config/log changes."
    )
    print(json.dumps({
        "injectSteps": [
            {"systemMessage": {"systemMessage": msg}}
        ]
    }))


if __name__ == "__main__":
    main()
