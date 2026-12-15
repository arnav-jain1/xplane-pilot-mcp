"""Local defaults for a standalone server installation."""
from pathlib import Path

DEFAULT_BASE_URL = "http://127.0.0.1:8086/api/v3"
DEFAULT_LOG_DIR = Path.home() / ".xplane-pilot-mcp" / "logs"
