#!/usr/bin/env python3

import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class GestureControl(Node):

    def __init__(self):
        super().__init__('gesture_control')

        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.cap = cv2.VideoCapture(0)

        self.mpHands = mp.solutions.hands
        self.hands = self.mpHands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7)

        self.drawer = mp.solutions.drawing_utils

    def count_fingers(self, hand_landmarks):

        tips = [4, 8, 12, 16, 20]
        fingers = []

        # Thumb
        if hand_landmarks.landmark[tips[0]].x < hand_landmarks.landmark[tips[0]-1].x:
            fingers.append(1)
        else:
            fingers.append(0)

        # Other fingers
        for tip in tips[1:]:
            if hand_landmarks.landmark[tip].y < hand_landmarks.landmark[tip-2].y:
                fingers.append(1)
            else:
                fingers.append(0)

        return sum(fingers)

    def run(self):

        while rclpy.ok():

            success, frame = self.cap.read()

            if not success:
                continue

            frame = cv2.flip(frame, 1)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            results = self.hands.process(rgb)

            twist = Twist()

            gesture = "STOP"

            if results.multi_hand_landmarks:

                for hand in results.multi_hand_landmarks:

                    self.drawer.draw_landmarks(
                        frame,
                        hand,
                        self.mpHands.HAND_CONNECTIONS)

                    fingers = self.count_fingers(hand)

                    if fingers == 1:
                        gesture = "FORWARD"
                        twist.linear.x = 0.3

                    elif fingers == 2:
                        gesture = "BACKWARD"
                        twist.linear.x = -0.3

                    elif fingers == 3:
                        gesture = "LEFT"
                        twist.angular.z = 0.8

                    elif fingers == 4:
                        gesture = "RIGHT"
                        twist.angular.z = -0.8

                    else:
                        gesture = "STOP"

            self.publisher.publish(twist)

            cv2.putText(frame,
                        gesture,
                        (30,50),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1,
                        (0,255,0),
                        2)

            cv2.imshow("Gesture Control", frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        self.cap.release()
        cv2.destroyAllWindows()


def main():

    rclpy.init()

    node = GestureControl()

    node.run()

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()