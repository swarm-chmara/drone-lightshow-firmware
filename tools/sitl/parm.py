"""ArduPilot parameter files (.parm): read, combine and compare with a vehicle.

The accepted format is read the same way by SITL --defaults
(AP_Param::parse_param_line, Copter-4.7.3) and by MAVProxy `param load`
(pymavlink 2.4.50, mavparm.MAVParmDict.load); Mission Planner is UNVERIFIED:

    NAME VALUE      one parameter per line, separated by spaces, a tab or a comma
    # comment       only as a whole line, starting in the first column

The reader is stricter than both on purpose. A comment after a value works in
ArduPilot (ignored as a flag) and in pymavlink (stripped), but other loaders
were not checked, so it is rejected here. ArduPilot reads a file in 100-byte
chunks (AP_Param::load_defaults_file), so a longer line would be split in two.
"""

import math
import re
from pathlib import Path

# ArduPilot's line buffer is 100 bytes, newline and terminating NUL included.
MAX_LINE = 96
# AP_MAX_NAME_SIZE is 16 (AP_Param.h); names are upper case and matched exactly.
_NAME = re.compile(r"[A-Z][A-Z0-9_]{0,15}\Z")


class ParmError(ValueError):
    pass


def parse_parm(text, source="<text>"):
    """Returns {name: value} in file order; raises ParmError at the first bad line."""
    params = {}
    for number, line in enumerate(text.splitlines(), start=1):
        where = f"{source}:{number}"
        if len(line) > MAX_LINE:
            raise ParmError(f"{where}: longer than {MAX_LINE} characters")
        if not line.strip() or line.startswith("#"):
            continue
        if line.lstrip().startswith("#"):
            raise ParmError(f"{where}: a comment must start in the first column")
        fields = line.replace(",", " ").split()
        if len(fields) != 2:
            raise ParmError(f"{where}: expected 'NAME VALUE', got {line.strip()!r}")
        name, value_text = fields
        if not _NAME.match(name):
            raise ParmError(f"{where}: bad parameter name {name!r}")
        try:
            value = float(value_text)
        except ValueError:
            raise ParmError(f"{where}: bad value {value_text!r}") from None
        if not math.isfinite(value):
            raise ParmError(f"{where}: bad value {value_text!r}")
        if name in params:
            raise ParmError(f"{where}: {name} is set twice")
        params[name] = value
    return params


def read_parm(path):
    path = Path(path)
    return parse_parm(path.read_text(), str(path))


def merge(*layers):
    """Later layers win, as with SITL --defaults a.parm,b.parm."""
    out = {}
    for layer in layers:
        out.update(layer)
    return out


def same_value(expected, actual):
    """PARAM_VALUE carries a float32, so compare at float32 resolution."""
    return math.isclose(expected, actual, rel_tol=1e-6, abs_tol=1e-6)


def check_params(expected, get):
    """Compares a vehicle with `expected`; get(name) returns its value or None.

    Returns the problems found, an empty list when everything matches. A name
    the vehicle does not answer for is usually a typo or a parameter that this
    firmware build does not have.
    """
    problems = []
    for name, want in expected.items():
        got = get(name)
        if got is None:
            problems.append(f"{name}: no answer (unknown parameter?)")
        elif not same_value(want, got):
            problems.append(f"{name} is {got:g}, expected {want:g}")
    return problems
