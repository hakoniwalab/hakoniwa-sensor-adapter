import json
from pathlib import Path

import jsonschema


def main():
    schemas = Path(__file__).resolve().parents[1] / "schemas"
    schema = json.loads((schemas / "implementation-libraries.schema.json").read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator.check_schema(schema)
    validator = jsonschema.Draft202012Validator(schema)
    examples = schemas / "examples" / "implementation-libraries"
    for folder, valid in [("valid", True), ("invalid", False)]:
        for path in sorted((examples / folder).glob("*.json")):
            config = json.loads(path.read_text(encoding="utf-8"))
            if validator.is_valid(config) != valid:
                raise SystemExit(f"FAIL {path.name} should be {folder}")


if __name__ == "__main__":
    main()
