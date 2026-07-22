import sys
import os

class TelemetryDashboard:
    def __init__(self, title="SYSTEM TELEMETRY"):
        self.title = title
        # Stores keys in insertion order: key -> {"value": val, "description": desc}
        self._registry = {}
        
        # Clear screen once at initialization
        os.system('cls' if os.name == 'nt' else 'clear')

    def update(self, key, value, description=None):
        """
        Updates an existing variable or adds a new one.
        If the variable already exists, its existing description is preserved.
        """
        if key in self._registry:
            # Preserve existing description if a new one isn't provided
            if description is not None:
                self._registry[key]["description"] = description
            self._registry[key]["value"] = value
        else:
            # Register new variable
            self._registry[key] = {
                "value": value,
                "description": description or ""
            }
        
        # Redraw terminal automatically whenever data changes
        self._render()

    def _render(self):
        """Iterates through all dictionary values and redraws the terminal."""
        output = [f"=== {self.title} ==="]

        # Loop through every stored variable
        for name, info in self._registry.items():
            val = info["value"]
            desc = info["description"]
            
            # Format nicely depending on whether description exists
            if desc:
                line = f"{desc:<25} ({name}): {val}"
            else:
                line = f"{name:<25}: {val}"
                
            # Pad line with trailing spaces to clear previous text overhangs
            output.append(f"{line:<60}")

        output.append("=" * 40)

        # Move cursor to top-left (ANSI) and print in a single batch
        sys.stdout.write("\033[H")
        sys.stdout.write("\n".join(output) + "\n")
        sys.stdout.flush()