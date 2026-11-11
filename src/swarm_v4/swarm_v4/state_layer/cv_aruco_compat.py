"""OpenCV ArUco API compatibility (added for the ROS 2 Jazzy integration).

The v4 standalone code targets the OpenCV >= 4.7 object API (`cv2.aruco.ArucoDetector`,
`cv2.aruco.generateImageMarker`, `cv2.aruco.DetectorParameters()`). Ubuntu 24.04 / ROS 2 Jazzy ship
`python3-opencv` 4.6.0, which only has the older functional API. Rather than pip-installing a second
OpenCV over the apt one (which would shadow the cv2 used by cv_bridge and other ROS packages), this
module installs thin adapters onto `cv2.aruco` ONLY when the new names are missing. On OpenCV >= 4.7 it
does nothing. Detection itself is still OpenCV's own `cv2.aruco.detectMarkers`.

WHAT THIS FILE DOES:
  Importing this module patches missing OpenCV >= 4.7 ArUco names onto older
  OpenCV 4.6 so the same code runs on Ubuntu 24.04 / ROS 2 Jazzy. Import it once before using cv2.aruco.

HOW IT WORKS:
  install() runs on import; it adds generateImageMarker, DetectorParameters and an ArucoDetector wrapper
  only if they are missing, mapping them onto the old functional API (drawMarker / detectMarkers).
"""
import cv2

PATCHED = False


# Add the new-style ArUco API to old cv2 builds; returns True if anything was patched.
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
