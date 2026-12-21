#!/usr/bin/env python3
# Copyright (c) 2026 Alberto J. Tudela Roldán
# Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Upload a firmware image to the Minibot over WiFi.

Usage: ota_upload.py HOST FIRMWARE.bin

The user and the password are read from MINIBOT_UPDATE_USER and MINIBOT_UPDATE_PASSWORD and
default to the ones of include/config_transport.hpp.
"""

import base64
import os
import sys
import urllib.error
import urllib.request

CHUNK_BYTES = 4096
TIMEOUT_S = 120


class ProgressBody:
    """File-like body that prints the progress while urllib reads it."""

    def __init__(self, path):
        self._file = open(path, 'rb')
        self.size = os.path.getsize(path)
        self._sent = 0

    def read(self, size=-1):
        data = self._file.read(CHUNK_BYTES if size is None or size < 0 else size)
        self._sent += len(data)
        print(f'\rUploading: {100 * self._sent // self.size:3d} %', end='', flush=True)
        return data

    def close(self):
        self._file.close()


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 2
    host, path = argv[1], argv[2]
    user = os.environ.get('MINIBOT_UPDATE_USER', 'minibot')
    password = os.environ.get('MINIBOT_UPDATE_PASSWORD', 'minibot')
    token = base64.b64encode(f'{user}:{password}'.encode()).decode()

    body = ProgressBody(path)
    request = urllib.request.Request(
        f'http://{host}/update',
        data=body,
        method='POST',
        headers={
            'Authorization': f'Basic {token}',
            'Content-Type': 'application/octet-stream',
            'Content-Length': str(body.size),
        },
    )
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as response:
            print(f'\n{response.read().decode().strip()}')
        return 0
    except urllib.error.HTTPError as error:
        print(f'\nThe robot refused the image: {error.code} {error.read().decode().strip()}')
    except (urllib.error.URLError, OSError) as error:
        print(f'\nCannot reach {host}: {error}')
    finally:
        body.close()
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
