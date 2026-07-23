import socket
import struct
import threading

import cv2
import numpy as np

# Modify these properties if you want to run the server remotely for example
SIM_SERVER_UDP_IP = "0.0.0.0"
SIM_SERVER_UDP_PORT = 5600

class VisionRX:

    def __init__(self, data):
        self.data = data
        self.thread = threading.Thread(
            target=self._vision_loop,
            daemon=False
        )
        self.is_running = True
        self.thread.start()

    def get_thread_for_join(self):
        self.is_running = False
        return self.thread

    def _vision_loop(self):
        header_format = "<IHHIIQ"
        header_sz = struct.calcsize(header_format)
        frames = {}  # frame_id -> received associated frame data

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((SIM_SERVER_UDP_IP, SIM_SERVER_UDP_PORT))
        print("Listening for camera frames...")

        while self.is_running:
            packet, addr = sock.recvfrom(65536)  # max UDP size

            header = packet[:header_sz]
            payload = packet[header_sz:]

            # frame_id - identifier for this vision frame
            # chunk_id - identifier for this chunk packet of data of this frame
            # total_chunks - total number of chunk packets that make up this frame
            # jpeg_size - full size of jpeg data
            # payload_size - size of this packet
            # sim_time_ns - frame's epoch timestamp in ns on the server
            frame_id, chunk_id, total_chunks, jpeg_size, payload_size, sim_time_ns = struct.unpack(header_format, header)

            if frame_id not in frames:
                frames[frame_id] = {
                    "chunks": {},
                    "total": total_chunks,
                    "size": jpeg_size,
                    "time": sim_time_ns
                }

            frames[frame_id]["chunks"][chunk_id] = payload

            # Check if frame is complete
            if len(frames[frame_id]["chunks"]) == total_chunks:
                jpeg_bytes = bytearray()

                frame_complete = True
                for i in range(total_chunks):
                    if i not in frames[frame_id]["chunks"]:
                        print('Missing packet %s in frame %s' % (i, frame_id,))
                        frame_complete = False
                        continue
                    jpeg_bytes.extend(frames[frame_id]["chunks"][i])

                if not frame_complete:
                    del frames[frame_id]
                    continue

                img_array = np.frombuffer(jpeg_bytes, dtype=np.uint8)
                image = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
                if image is not None:
                    self.process_frame(frame_id, image)
                else:
                    print(f"Failed to decode frame: {frame_id}")

                del frames[frame_id]

    def process_frame(self, frame_id, img):
        # 1. Convert frame to HSV color space
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        # 2. Define orange HSV range & create binary mask (white = orange, black = other)
        # Expanded & more forgiving HSV range for orange gates
        lower_orange = np.array([0, 80, 80])
        upper_orange = np.array([25, 255, 255])
        mask = cv2.inRange(hsv, lower_orange, upper_orange)

        # Fill small holes and connect fragmented orange parts
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # 3. Convert 1-channel mask (grayscale) to 3-channel (BGR) so we can draw colored dots
        display_mask = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)

        # 4. Locate orange pixel coordinates
        orange_y, orange_x = np.where(mask > 0)
        pixel_count = len(orange_x)

        tld = self.data.get("tld")

        if pixel_count > 0:
            # Calculate median target point
            med_x = int(np.median(orange_x))
            med_y = int(np.median(orange_y))

            self.data["orange_med_x"] = med_x
            self.data["orange_med_y"] = med_y
            self.data["orange_pixel_count"] = pixel_count

            # --- DRAW TARGET MARKER ON THE MASK WINDOW ---
            # Big solid dot at the median point (BGR: Red)
            cv2.circle(display_mask, (med_x, med_y), radius=8, color=(0, 0, 255), thickness=-1)
            
            # Subtle crosshair lines around the point for extra precision
            cv2.line(display_mask, (med_x - 15, med_y), (med_x + 15, med_y), (0, 0, 255), 2)
            cv2.line(display_mask, (med_x, med_y - 15), (med_x, med_y + 15), (0, 0, 255), 2)

            if tld:
                tld.update("org_avg", f"({med_x}, {med_y})", "Orange Target (X,Y):")
                tld.update("org_cnt", f"{pixel_count} px", "Orange Pixel Count:")
        else:
            self.data["orange_med_x"] = None
            self.data["orange_med_y"] = None
            self.data["orange_pixel_count"] = 0

            if tld:
                tld.update("org_avg", "N/A", "Orange Target (X,Y):")
                tld.update("org_cnt", "0 px", "Orange Pixel Count:")

        # 5. Display the window
        cv2.imshow("Orange Gate Tracking (HSV Mask)", display_mask)
        cv2.waitKey(1)  # Keeps the window responsive and renders the image