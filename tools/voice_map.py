"""Load and validate the voice command map.

The map turns a recognized command ID into an intent. Keeping it in JSON means
new phrases are added without rebuilding the handset firmware.
"""

import json
from pathlib import Path


ACTIONS = {"forward", "backward", "turn", "target", "home", "stop", "fast", "level", "macro"}
MACRO_ACTIONS = {"forward", "backward", "turn", "stop"}
DEFAULT_PATH = Path(__file__).with_name("voice_map.json")


class VoiceMapError(ValueError):
    """Raised when the voice map is missing, malformed or inconsistent."""


def _number(value, low, high, label):
    if type(value) not in (int, float) or not low <= value <= high:
        raise VoiceMapError("%s must be a number between %s and %s" % (label, low, high))
    return value


class VoiceMap:
    def __init__(self, path=None):
        self.path = Path(path) if path else None
        self.version = 1
        self.defaults = {"level": 20, "ms": 500}
        self.commands = {}
        if self.path is not None:
            self.load(self.path)

    def load(self, path):
        path = Path(path)
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except OSError as exc:
            raise VoiceMapError("Could not read voice map %s: %s" % (path, exc)) from exc
        except json.JSONDecodeError as exc:
            raise VoiceMapError("Voice map %s is not valid JSON: %s" % (path, exc)) from exc
        if not isinstance(data, dict):
            raise VoiceMapError("Voice map must be a JSON object")

        version = data.get("version", 1)
        if version != 1:
            raise VoiceMapError("Unsupported voice map version %r" % (version,))

        defaults = data.get("defaults", {})
        if not isinstance(defaults, dict):
            raise VoiceMapError("defaults must be an object")
        level = defaults.get("level", 20)
        millis = defaults.get("ms", 500)
        if type(level) is not int or not 1 <= level <= 30:
            raise VoiceMapError("defaults.level must be an integer between 1 and 30")
        if type(millis) not in (int, float) or not 50 <= millis <= 5000:
            raise VoiceMapError("defaults.ms must be between 50 and 5000")

        commands = data.get("commands", {})
        if not isinstance(commands, dict):
            raise VoiceMapError("commands must be an object")

        self.version = version
        self.defaults = {"level": level, "ms": millis}
        parsed = {}
        for key, spec in commands.items():
            try:
                command_id = int(key)
            except (TypeError, ValueError) as exc:
                raise VoiceMapError("Command ID %r is not an integer" % (key,)) from exc
            if not 1 <= command_id <= 255:
                raise VoiceMapError("Command ID %d is outside 1..255" % command_id)
            parsed[command_id] = self._validate(command_id, spec, macro=False)
        self.commands = parsed
        self.path = path
        return self

    def _validate(self, command_id, spec, macro):
        if not isinstance(spec, dict):
            raise VoiceMapError("Command %d must be an object" % command_id)
        action = spec.get("do")
        if action not in ACTIONS:
            raise VoiceMapError("Command %d has unknown action %r" % (command_id, action))
        if macro and action not in MACRO_ACTIONS:
            raise VoiceMapError("Command %d cannot nest %r inside a macro" % (command_id, action))

        intent = {"do": action}
        if "local" in spec:
            intent["local"] = bool(spec["local"])

        if action in ("forward", "backward"):
            millis = spec.get("ms", self.defaults["ms"])
            _number(millis, 50, 5000, "command %d ms" % command_id)
            intent["ms"] = millis
            if "level" in spec:
                level = spec["level"]
                if type(level) is not int or not 1 <= level <= 30:
                    raise VoiceMapError("Command %d level must be 1..30" % command_id)
                intent["level"] = level
        elif action == "turn":
            degrees = spec.get("deg")
            _number(degrees, -360, 360, "command %d deg" % command_id)
            if degrees == 0:
                raise VoiceMapError("Command %d turn angle must be nonzero" % command_id)
            intent["deg"] = float(degrees)
            if "level" in spec:
                level = spec["level"]
                if type(level) is not int or not 1 <= level <= 30:
                    raise VoiceMapError("Command %d level must be 1..30" % command_id)
                intent["level"] = level
        elif action == "target":
            target = spec.get("target")
            if not isinstance(target, str) or not target.strip():
                raise VoiceMapError("Command %d target must be a non-empty string" % command_id)
            intent["target"] = target.strip()
        elif action == "level":
            delta = spec.get("delta", 5)
            if type(delta) is not int or not 1 <= abs(delta) <= 20:
                raise VoiceMapError("Command %d level delta must be an integer 1..20" % command_id)
            intent["delta"] = delta
        elif action == "macro":
            steps = spec.get("steps")
            if not isinstance(steps, list) or not 1 <= len(steps) <= 12:
                raise VoiceMapError("Command %d macro needs 1..12 steps" % command_id)
            intent["steps"] = [self._validate(command_id, step, macro=True) for step in steps]
        return intent

    def resolve(self, command_id):
        return self.commands.get(command_id)

    def describe(self):
        return {
            "version": self.version,
            "path": str(self.path) if self.path else None,
            "defaults": dict(self.defaults),
            "commands": {str(key): value["do"] for key, value in sorted(self.commands.items())},
        }
