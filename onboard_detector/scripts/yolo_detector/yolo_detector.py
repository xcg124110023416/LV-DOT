#!/usr/bin/env python
import rospy
import cv2
import numpy as np
import torch
import os
import std_msgs
from sensor_msgs.msg import Image
# from sensor_msgs.msg import poin
from vision_msgs.msg import Detection2DArray
from vision_msgs.msg import Detection2D
from cv_bridge import CvBridge
from utils.tool import handle_preds
from module.detector import Detector

target_classes = ["person"]


path_curr = os.path.dirname(__file__)
img_topic = "/camera/color/image_raw"
device = "cuda" if torch.cuda.is_available() else "cpu"
weight = "weights/weight_AP05:0.253207_280-epoch.pth"
class_names = "config/coco.names"
thresh = 0.65

class yolo_detector:
    def __init__(self):
        print("[onboardDetector]: yolo detector init...")

        self.latest_frame = None
        self.last_image_stamp = None


        # init and load
        self.model = Detector(80, True).to(device)
        self.model.load_state_dict(torch.load(os.path.join(path_curr, weight), map_location=device))
        self.model.eval()

        # subscriber
        self.br = CvBridge()
        self.img_sub = rospy.Subscriber(img_topic, Image, self.image_callback)

        # publisher
        self.img_pub = rospy.Publisher("yolo_detector/detected_image", Image, queue_size=10)
        self.bbox_pub = rospy.Publisher("yolo_detector/detected_bounding_boxes", Detection2DArray, queue_size=10)
        self.time_pub = rospy.Publisher("yolo_detector/yolo_time", std_msgs.msg.Float64, queue_size=1)

        rospy.Timer(rospy.Duration(0.033), self.detect_callback)

    def image_callback(self, msg):
        image = self.br.imgmsg_to_cv2(msg, "bgr8")
        self.latest_frame = (msg.header, image)

    def detect_callback(self, event):
        frame = self.latest_frame
        if frame is None:
            return
        header, image = frame
        if header.stamp.is_zero() or (
                self.last_image_stamp is not None and header.stamp <= self.last_image_stamp):
            return

        start_time = rospy.Time.now()
        output = self.inference(image)
        detected_image, boxes = self.postprocess(image, output)
        self.last_image_stamp = header.stamp
        self.time_pub.publish((rospy.Time.now() - start_time).to_sec())

        self.publish_boxes(header, boxes)
        image_msg = self.br.cv2_to_imgmsg(detected_image, "bgr8")
        image_msg.header = header
        self.img_pub.publish(image_msg)

    def publish_boxes(self, header, boxes):
        msg = Detection2DArray()
        msg.header = header
        for x1, y1, x2, y2, category in boxes:
            if category in target_classes:
                detection = Detection2D()
                detection.header = header
                detection.bbox.center.x = (x1 + x2) / 2.0
                detection.bbox.center.y = (y1 + y2) / 2.0
                detection.bbox.size_x = abs(x2 - x1)
                detection.bbox.size_y = abs(y2 - y1)
                msg.detections.append(detection)
        self.bbox_pub.publish(msg)

    def inference(self, ori_img):
        # image pre-processing
        res_img = cv2.resize(ori_img, (352, 352), interpolation = cv2.INTER_LINEAR) 
        img = res_img.reshape(1, 352, 352, 3)
        img = torch.from_numpy(img.transpose(0, 3, 1, 2))
        img = img.to(device).float() / 255.0    

        # inference
        preds = self.model(img)
        output = handle_preds(preds, device, thresh)
        return output

    def postprocess(self, ori_img, output):
        LABEL_NAMES = []
        with open(os.path.join(path_curr, class_names), 'r') as f:
            for line in f.readlines():
                LABEL_NAMES.append(line.strip())
        
        H, W, _ = ori_img.shape
        scale_h, scale_w = H / 352., W / 352.

        detected_boxes = []
        for box in output[0]:
            box = box.tolist()
           
            obj_score = box[4]
            category = LABEL_NAMES[int(box[5])]
            x1, y1 = int(box[0] * W), int(box[1] * H)
            x2, y2 = int(box[2] * W), int(box[3] * H)
            detected_box = [x1, y1, x2, y2, category]
            detected_boxes.append(detected_box)

            cv2.rectangle(ori_img, (x1, y1), (x2, y2), (255, 255, 0), 2)
            cv2.putText(ori_img, '%.2f' % obj_score, (x1, y1 - 5), 0, 0.7, (0, 255, 0), 2)  
            cv2.putText(ori_img, category, (x1, y1 - 25), 0, 0.7, (0, 255, 0), 2)
        return ori_img, detected_boxes
