"""Best-effort atomic telemetry snapshots across Windows and WSL readers.

A locked destination must never kill the producer. Consumers enforce freshness
and stop when updates are unavailable; the next frame retries publication.
"""
import json
import logging
import os
from pathlib import Path
import tempfile
import time

_warnings={}


def write_snapshot(path, value):
    path=Path(path)
    temporary=None
    try:
        with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=path.parent,
                                         prefix=path.stem+'.',suffix='.tmp',delete=False) as stream:
            temporary=Path(stream.name)
            json.dump(value,stream,allow_nan=False)
        os.replace(temporary,path)
        return True
    except OSError as error:
        now=time.monotonic()
        if now-_warnings.get(str(path),-float('inf'))>5.:
            logging.getLogger(__name__).warning('Snapshot nao publicado (%s): %s; nova tentativa no proximo ciclo',path.name,error)
            _warnings[str(path)]=now
        return False
    finally:
        if temporary is not None:
            try:
                temporary.unlink(missing_ok=True)
            except OSError:
                pass
