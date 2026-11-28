import io
import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np

from laptop.scene_cases import SceneCases
from laptop.status_ui import Monitor, dashboard_handler


class OrientedCasesTests(unittest.TestCase):
    def test_known_background_flip_transient_change_and_return(self):
        rng = np.random.default_rng(3)
        image = rng.integers(40,160,(180,320,3),np.uint8)
        image[:90] //= 3
        other = np.full_like(image,[30,210,50])
        cases = SceneCases()
        session = object()
        def observe(frame,t):
            return cases.assign(frame,t,session)
        self.assertEqual(observe(image,0),1)
        self.assertEqual(observe(cv2.rotate(image,cv2.ROTATE_180),.25),1)
        self.assertIsNone(observe(other,.5))
        self.assertEqual(observe(image,.75),1)
        for t in (1,1.25):
            self.assertIsNone(observe(other,t))
        self.assertEqual(observe(other,1.5),2)
        for t in (1.75,2):
            self.assertIsNone(observe(image,t))
        self.assertEqual(observe(image,2.25),1)

    def test_detected_flip_sends_one_bit_and_unchanged_jpegs(self):
        monitor = Monitor(notch_hz=4)
        scene = np.random.default_rng(2).integers(0,255,(180,320,3),dtype=np.uint8)
        monitor.roll.observe(0,scene,0.)
        for i in range(37):
            turned = cv2.warpAffine(scene,cv2.getRotationMatrix2D((160,90),5*i,1),(320,180),
                                    borderMode=cv2.BORDER_REFLECT)
            monitor.roll.observe(0,turned,(i+1)/30)
        self.assertEqual(monitor.roll.orientation(),"inverted")
        # An asymmetric image makes 180-degree rotation distinguishable from mirroring.
        a = np.zeros((90,160,3),np.uint8)
        a[:35,:70] = [10,40,230]
        b = np.roll(a,60,axis=1)
        payloads = [cv2.imencode(".jpg",frame)[1].tobytes() for frame in (a,b)]
        for channel,jpeg in enumerate(payloads):
            monitor.frame(channel,1,jpeg)
        handler = dashboard_handler(monitor,SimpleNamespace(port=8765))
        def get(path,bit):
            request = Mock(path=path,wfile=io.BytesIO())
            handler.do_GET(request)
            request.send_response.assert_called_once_with(200)
            request.send_header.assert_any_call("X-Frame-Inverted",str(bit))
            return request.wfile.getvalue()
        original = struct.pack("!I",len(payloads[0]))+b"".join(payloads)
        self.assertEqual(get("/display",1),original)
        monitor.roll.display_inverted = False
        self.assertEqual(get("/pair",1),original)
        monitor.frame(1,None,payloads[1])
        self.assertEqual(get("/display",0),struct.pack("!I",0)+payloads[1])
