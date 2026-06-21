import json
import uuid
import threading
import time
import websocket
from datetime import datetime

class TronRobot:
    def __init__(self, on_message_callback, accid="WF_TRON1A_111", ws_uri="ws://10.192.1.2:5000"):
        self.on_message_callback = on_message_callback
        self.accid = accid
        self.ws_uri = ws_uri
        self.should_exit = False
        self.ws_client = websocket.WebSocketApp(
            self.ws_uri,
            on_open=self.on_open,
            on_message=self.on_message,
            on_close=self.on_close
        )

    def generate_guid(self):
        return str(uuid.uuid4())

    def send_request(self, title, data=None):
        if data is None:
            data = {}
        
        message = {
            "accid": self.accid,
            "title": title,
            "timestamp": int(time.time() * 1000),
            "guid": self.generate_guid(),
            "data": data
        }

        message_str = json.dumps(message)
        
        if self.ws_client:
            self.ws_client.send(message_str)

    def on_open(self, ws):
        print("Connected!")

    def on_message(self, ws, message):
        self.on_message_callback(message)

    def on_close(self, ws, close_status_code, close_msg):
        print("Connection closed.")

    def close_connection(self):
        if self.ws_client:
            self.ws_client.close()

    def run(self):
        print("Press Ctrl+C to exit.")
        self.ws_client.run_forever()

def main():
    robot = TronRobot()
    robot.run()

if __name__ == "__main__":
    main()