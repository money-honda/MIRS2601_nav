#!/usr/bin/env python3

import argparse
import asyncio
import websockets


DEFAULT_MESSAGE = 'hello from TurboWarp websocket test'


async def send_message(uri, message, listen):
    async with websockets.connect(uri) as websocket:
        await websocket.send(message)
        response = await websocket.recv()
        print(response)
        if listen:
            while True:
                print(await websocket.recv())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--uri', default='ws://127.0.0.1:8765')
    parser.add_argument('--listen', action='store_true')
    parser.add_argument('message', nargs='?', default=DEFAULT_MESSAGE)
    args = parser.parse_args()

    try:
        asyncio.run(send_message(args.uri, args.message, args.listen))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
