"""Channel policy data files. No channel number lives in code.

Two files, both mandatory for a channel command:

* allowed channels (``p30-allowed-channels/v1``): **only** a channel listed
  here may be touched. An empty list allows nothing. During the first live
  phases this holds the one bench channel being mapped.
* protected channels (``p30-protected-channels/v1``): a channel listed here is
  always refused, even if it is also allowed.

Format::

    {
      "schema": "p30-allowed-channels/v1",
      "numbering": "index0",
      "allowed": [ {"channel": 7, "reason": "bench board"} , 9 ]
    }

``numbering`` must be ``"index0"``: indexes 0-19, where the box's screen
label "01" is index 0. Keys starting with ``_`` are comments. Anything else is
fail-closed: unknown keys, duplicate keys (anywhere in the document),
duplicate channels, non-integer or out-of-range channels.
"""

from __future__ import annotations

import json
from typing import Dict, List, Tuple

from .codec import NUM_CHANNELS
from .paths import PathRefused, open_read

KINDS = ("allowed", "protected")


class PolicyError(ValueError):
    pass


def _no_duplicates(pairs: List[Tuple[str, object]]) -> Dict[str, object]:
    out: Dict[str, object] = {}
    for key, value in pairs:
        if key in out:
            raise PolicyError("duplicate JSON key %r" % key)
        out[key] = value
    return out


def load_channel_list(path: str, kind: str) -> Dict[int, str]:
    if kind not in KINDS:
        raise ValueError(kind)
    schema = "p30-%s-channels/v1" % kind
    try:
        with open_read(path, "%s-channels" % kind) as fh:
            doc = json.load(fh, object_pairs_hook=_no_duplicates)
    except PathRefused as exc:
        raise PolicyError(str(exc))
    except PolicyError:
        raise
    except (OSError, ValueError) as exc:
        raise PolicyError("cannot read %s-channels file %s: %s" % (kind, path, exc))
    if not isinstance(doc, dict):
        raise PolicyError("%s-channels file must be a JSON object" % kind)
    unknown = sorted(k for k in doc if k not in ("schema", "numbering", kind) and not k.startswith("_"))
    if unknown:
        raise PolicyError("unknown key(s) in %s-channels file: %s" % (kind, ", ".join(unknown)))
    if doc.get("schema") != schema:
        raise PolicyError("%s-channels schema must be %r" % (kind, schema))
    if doc.get("numbering") != "index0":
        raise PolicyError('%s-channels "numbering" must be "index0" (screen 01 = index 0)' % kind)
    entries = doc.get(kind)
    if not isinstance(entries, list):
        raise PolicyError('%s-channels "%s" must be a list' % (kind, kind))
    out: Dict[int, str] = {}
    for entry in entries:
        reason = ""
        if isinstance(entry, dict):
            extra = sorted(k for k in entry if k not in ("channel", "reason"))
            if extra:
                raise PolicyError("unknown key(s) in a %s entry: %s" % (kind, ", ".join(extra)))
            channel = entry.get("channel")
            reason = str(entry.get("reason", ""))
        else:
            channel = entry
        if isinstance(channel, bool) or not isinstance(channel, int):
            raise PolicyError("%s channel %r is not an integer" % (kind, channel))
        if not 0 <= channel < NUM_CHANNELS:
            raise PolicyError("%s channel %d is outside 0..%d" % (kind, channel, NUM_CHANNELS - 1))
        if channel in out:
            raise PolicyError("%s channel %d is listed twice" % (kind, channel))
        out[channel] = reason
    return out
