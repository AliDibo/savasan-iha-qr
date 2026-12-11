#!/usr/bin/env python3
"""Elle bir görev komutu gönder - yer istasyonunun yerine geçer.

    python3 sim/tools/command.py takeoff
    python3 sim/tools/command.py align
    python3 sim/tools/command.py hold
    python3 sim/tools/command.py abort

NEDEN GEREKLİ: main.py FSM döngüsünü AUTO_START altında başlatır, ama ilk
durum IdleState'tir ve onun update()'i `pass`'tir -- yani IDLE bir SON
durumdur ve uçak kendi başına hiç kalkmaz. Gerçek bir görevde bu
komutları yer istasyonu gönderir.

ZİNCİR (states/ içinden okundu):
    IDLE     --"takeoff" komutu--> TAKEOFF
    TAKEOFF  --otomatik---------->  HOLD          (hedef irtifada)
    HOLD     --"align" komutu---->  LOITER_ALIGN
    ALIGN    --otomatik---------->  APPROACH      (hizalanınca)
    APPROACH --otomatik---------->  DIVE          (tetik mesafesinde)
    DIVE     --otomatik---------->  PULL_UP       (taban YA DA QR okundu)
    PULL_UP  --otomatik---------->  HOLD
Yani dışarıdan yalnızca İKİ komut gerekir: takeoff ve align.
"""
import asyncio
import json
import sys

import websockets

URL = "ws://127.0.0.1:8765"
VALID = ("takeoff", "align", "hold", "abort", "idle", "pursuit")


async def send(command):
    async with websockets.connect(URL) as ws:
        await ws.send(json.dumps({"command": command}))
        print("sent: %s" % command)


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in VALID:
        print(__doc__)
        print("valid commands: %s" % ", ".join(VALID))
        return 1
    asyncio.run(send(sys.argv[1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
