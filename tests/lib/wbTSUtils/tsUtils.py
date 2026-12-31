import os
import re
import sys

from typing import cast

from controller import Camera, Emitter, Lidar, Node, RangeFinder, Supervisor

tsResultsFilename = "../../../output.txt"
EXIT_SUCCESS = 0
EXIT_FAILURE = 1


# To accommodate tests where a supervisor is needed, the test-suite class
# inherits from Supervisor. It is the responsibility of tests to ensure
# that they only use supervisor methods if they are able to.
class TSUtils(Supervisor):
    def __init__(self):
        super().__init__()
        self.testName = os.path.splitext(os.path.basename(sys.argv[0]))[0]
        self.tsEmitter = cast(Emitter, self.getDevice("ts_emitter"))

        self._notifyControllerStatus(True)

    def _notifyControllerStatus(self, running):
        self.tsEmitter.send(f'ts {1 if running else 0} {os.getpid()}')

    def sendSuccess(self):
        with open(tsResultsFilename, 'a') as tsResultsFile:
            tsResultsFile.write(f'OK: {self.testName}\n')

        print(f'OK: {self.testName}')

        self._notifyControllerStatus(False)
        exit(EXIT_SUCCESS)

    def _saveRangeImage(self, filename, image, width, height):
        if not image:
            return

        with open(filename, 'w') as file:
            for y in range(height):
                for x in range(width):
                    file.write(f'{image[y * width + x]} ')
                file.write('\n')

    def _saveDeviceMeasurements(self):
        path = os.getenv('TEST_SUITE_DIAGNOSTICS_PATH')
        if not path:
            return

        for i in range(self.getNumberOfDevices()):
            dev = self.getDeviceByIndex(i)
            assert dev
            type = dev.getNodeType()

            device_name = re.sub(r'[^\w\-]', '_', dev.getName())

            ext = 'png' if type == Node.CAMERA else 'txt'
            filename = os.path.join(path, f'{self.testName}_{device_name}.{ext}')

            match type:
                case Node.CAMERA:
                    dev = cast(Camera, dev)
                    if dev.getSamplingPeriod() > 0 and dev.getImage():
                        dev.saveImage(filename, 100)
                case Node.RANGE_FINDER:
                    dev = cast(RangeFinder, dev)
                    if dev.getSamplingPeriod() > 0:
                        self._saveRangeImage(filename, dev.getRangeImage(), dev.getWidth(), dev.getHeight())
                case Node.LIDAR:
                    dev = cast(Lidar, dev)
                    if dev.getSamplingPeriod() > 0:
                        self._saveRangeImage(filename, dev.getRangeImage(), dev.getHorizontalResolution(),
                                             dev.getNumberOfLayers())

    def sendErrorAndExit(self, errorMsg):
        with open(tsResultsFilename, 'a') as tsResultsFile:
            tsResultsFile.write(f'FAILURE with {self.testName}: {errorMsg}\n')

        print(f'FAILURE with {self.testName}: {errorMsg}')

        self._saveDeviceMeasurements()

        self._notifyControllerStatus(False)
        exit(EXIT_FAILURE)
