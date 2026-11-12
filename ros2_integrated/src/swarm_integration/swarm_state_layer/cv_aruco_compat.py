"""OpenCV ArUco API compatibility (added for the ROS 2 Jazzy integration).

The v4 standalone code targets the OpenCV >= 4.7 object API (`cv2.aruco.ArucoDetector`,
`cv2.aruco.generateImageMarker`, `cv2.aruco.DetectorParameters()`). Ubuntu 24.04 / ROS 2 Jazzy ship
`python3-opencv` 4.6.0, which only has the older functional API. Rather than pip-installing a second
OpenCV over the apt one (which would shadow the cv2 used by cv_bridge and other ROS packages), this
module installs thin adapters onto `cv2.aruco` ONLY when the new names are missing. On OpenCV >= 4.7 it
does nothing. Detection itself is still OpenCV's own `cv2.aruco.detectMarkers`.
"""
import cv2

PATCHED = False


def install():
    global PATCHED
    if not hasattr(cv2, 'aruco'):
        raise ImportError('cv2.aruco not available: install python3-opencv (contrib) or opencv-contrib-python')
    a = cv2.aruco
    if hasattr(a, 'ArucoDetector') and hasattr(a, 'generateImageMarker'):
        return False

    if not hasattr(a, 'generateImageMarker'):
        def generateImageMarker(dictionary, marker_id, side_pixels, img=None, borderBits=1):
            return a.drawMarker(dictionary, int(marker_id), int(side_pixels), img, borderBits)
        a.generateImageMarker = generateImageMarker

    # In 4.6 `DetectorParameters()` exists but may not be default-initialised; prefer the factory.
    if hasattr(a, 'DetectorParameters_create'):
        _factory = a.DetectorParameters_create

        def DetectorParameters():
            return _factory()
        a.DetectorParameters = DetectorParameters

    if not hasattr(a, 'ArucoDetector'):
        class ArucoDetector:
            def __init__(self, dictionary, detectorParams=None, refineParams=None):
                self.dictionary = dictionary
                self.params = detectorParams if detectorParams is not None else a.DetectorParameters()

            def detectMarkers(self, image, corners=None, ids=None, rejectedImgPoints=None):
                return a.detectMarkers(image, self.dictionary, parameters=self.params)
        a.ArucoDetector = ArucoDetector
    PATCHED = True
    return True


install()
