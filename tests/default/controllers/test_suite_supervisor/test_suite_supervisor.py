# Copyright 1996-2026 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Supervisor used by the test suite."""

import sys
import shlex
import os.path
import subprocess
import time
from controller import Supervisor


class FileManager:
    """Encapsulate a file."""

    def __init__(self, filename):
        """Constructor. Check the validity of the file."""
        self.filename = filename
        if not os.path.isfile(self.filename):
            self.fatalError('File does not exist')

    def fatalError(self, msg):
        """Exit the controller with an error message."""
        sys.exit(self.__class__.__name__ + ' Error: ' + msg)


class IndexFileManager(FileManager):
    """Manage the index file."""

    def readIndex(self):
        """Get the current index."""
        file = open(self.filename)
        firstLine = file.readline().strip()
        index = int(firstLine)
        file.close()
        return index

    def incrementIndex(self):
        """Increment the index."""
        newIndex = self.readIndex() + 1
        assert newIndex >= 0
        file = open(self.filename, 'w')
        file.write(str(newIndex) + '\n')
        file.close()
        return newIndex


class SimulationFileManager(FileManager):
    """Manage the simulation file."""

    def countSimulations(self):
        """Get the simulation counter."""
        # count only lines having some content
        file = open(self.filename)
        counter = 0
        for line in file:
            if line.strip():
                counter += 1
        file.close()
        return counter

    def filenameAtLine(self, index):
        """Get the filename at a given line."""
        file = open(self.filename)
        lines = file.readlines()
        file.close()
        line = lines[index].strip()
        relativeFilename = line
        return relativeFilename


class OutputFileManager(FileManager):
    """Manage the output file."""

    def write(self, txt):
        """Write a result."""
        file = open(self.filename, 'a')
        file.write(txt)
        file.close()


class StdFileManager(FileManager):
    """Manage the file in which the test suite script saves what Webots prints on stdout or stderr.

    The file is never emptied, so that it can be read after a failure: a line appended when a world is over marks where
    the output of the next world starts.
    """

    endOfWorld = '### test_suite_supervisor: end of '

    def markEndOfWorld(self, world):
        """Append the line after which the output is the one of the next world."""
        with open(self.filename, 'a') as file:
            file.write(self.endOfWorld + world + '\n')

    def isEmpty(self):
        """Check if nothing was printed for the current world."""
        return not self.dump()

    def contains(self, expectedString, skippedPrefix=None):
        """Check if the expected string was printed for the current world, in a line not starting with the skipped prefix."""
        return any(expectedString in line for line in self.dump().split('\n')
                   if not (skippedPrefix and line.startswith(skippedPrefix)))

    def dump(self):
        """Return what was printed for the current world."""
        with open(self.filename, errors='replace') as file:
            previousWorlds, mark, output = file.read().rpartition(self.endOfWorld)
        return output.partition('\n')[2] if mark else output  # without the end of the line that marks the end of a world


class TestSuite (Supervisor):
    """Supervisor class."""

    if 'WEBOTS_TEST_SUITE' not in os.environ:
        sys.exit(0)

    # file path based on api, proto, parser, etc. folders
    indexFilename = 'worlds_index.txt'
    simulationFilename = 'worlds.txt'
    outputFilename = '../output.txt'
    tempWorldCounterFilename = '../world_counter.txt'
    # start of the line the supervisor prints on stdout for each world
    runPrefix = 'RUN: '

    def __init__(self, *args, **kwargs):
        """Supervisor constructor."""
        self.lastSimulation = False
        Supervisor.__init__(self, *args, **kwargs)

        self.isParserTest = "parser" in self.getCustomData()
        isDefaultWorld = "empty" in self.getCustomData()
        if isDefaultWorld:
            self.cwdPrefix = os.path.join('..', '..', '..', 'parser')
        else:
            self.cwdPrefix = os.path.join('..', '..')
        self.lastSimulation = False

        # prepare the next simulation
        self.indexFileManager = IndexFileManager(os.path.join(self.cwdPrefix, self.indexFilename))
        self.simulationFileManager = SimulationFileManager(os.path.join(self.cwdPrefix, self.simulationFilename))
        self.outputFileManager = OutputFileManager(os.path.join(self.cwdPrefix, self.outputFilename))

        currentIndex = self.indexFileManager.readIndex()
        self.currentSimulationFilename = self.simulationFileManager.filenameAtLine(currentIndex)
        print(self.runPrefix + self.currentSimulationFilename)

        nSimulations = self.simulationFileManager.countSimulations()
        if currentIndex + 1 >= nSimulations:
            self.lastSimulation = True

    def initParserTest(self):
        """Prepare for the parser tests."""
        self.stdoutFileManager = StdFileManager(os.path.join(self.cwdPrefix, '..', 'webots_stdout.txt'))
        self.stderrFileManager = StdFileManager(os.path.join(self.cwdPrefix, '..', 'webots_stderr.txt'))
        with open(os.path.join(self.cwdPrefix, 'expected_results.txt'), 'r') as expectedStringFile:
            content = expectedStringFile.readlines()
            self.expectedString = ""
            found = False
            localWorldPath = os.path.normpath(
                self.currentSimulationFilename.replace(os.path.dirname(os.path.abspath(self.cwdPrefix)) + os.sep, ''))
            for line in content:
                line.strip()
                if line:
                    [world, expected] = shlex.split(line)
                    if os.path.normpath(world) == localWorldPath:
                        found = True
                        if expected != 'VOID':
                            self.expectedString = expected
                            break
                line = expectedStringFile.readline()

        if not found:
            self.outputFileManager.write(
                'FAILURE with ' + self.currentSimulationFilename +
                ': world name not found in \'expected_results.txt\'\n'
            )
        return found

    def assessParserTest(self):
        """Check what Webots printed for the current world. Return False if the check has to be made again later."""
        success = False
        if self.expectedString:
            # the lines of the supervisor are skipped: they are not printed by Webots and they hold the path of a world,
            # which a message expected by a test could be a part of
            success = self.stderrFileManager.contains(self.expectedString) or \
                self.stdoutFileManager.contains(self.expectedString, self.runPrefix)
            if not success:
                if time.time() < self.parserTestDeadline:
                    # what Webots prints goes through the test suite script before it reaches the files
                    time.sleep(0.1)
                    return False
                self.outputFileManager.write(
                    'FAILURE with ' + self.currentSimulationFilename +
                    ': Expected message not found \"' + self.expectedString + '\"\n' +
                    'Webots loaded ' + self.getWorldPath() + ' and printed on stderr:\n' + self.stderrFileManager.dump() +
                    'and on stdout:\n' + self.stdoutFileManager.dump() + '\n'
                )
        else:
            success = self.stderrFileManager.isEmpty()
            if not success:
                self.outputFileManager.write(
                    'FAILURE with ' + self.currentSimulationFilename +
                    ': Some error messages detected:\n' + self.stderrFileManager.dump() + '\n'
                )

        self.parserTestStepCount = 0

        if success:
            self.outputFileManager.write(
                'OK: ' + os.path.splitext(os.path.basename(self.currentSimulationFilename))[0] + '\n'
            )
        return True

    def describeTimeout(self):
        """On macOS, save a screenshot and the list of processes in the diagnostics folder of the test suite.

        They show what a test that depends on another application, such as a browser, was waiting for.
        """
        folder = os.environ.get('TEST_SUITE_DIAGNOSTICS_PATH')
        if sys.platform != 'darwin' or not folder:
            return
        prefix = os.path.join(folder, os.path.splitext(os.path.basename(self.currentSimulationFilename))[0] + '_timeout')
        try:
            subprocess.run(['screencapture', '-x', prefix + '.png'], timeout=30)
            with open(prefix + '_processes.txt', 'w') as file:
                subprocess.run(['ps', '-axo', 'pid,ppid,etime,pcpu,command'], stdout=file, timeout=30)
        except (OSError, subprocess.SubprocessError):
            pass

    def loadNextWorld(self):
        if self.isParserTest:
            # before the next world is requested: what Webots prints while loading it comes after these marks
            # the marks are written directly to the files, not through Webots: a line that Webots printed for this world
            # and that reaches the files after them is taken for the output of the next world, which then fails with
            # "Some error messages detected" if it expects no message
            world = os.path.splitext(os.path.basename(self.currentSimulationFilename))[0]
            self.stdoutFileManager.markEndOfWorld(world)
            self.stderrFileManager.markEndOfWorld(world)
        IndexFileManager(os.path.join(self.cwdPrefix, self.tempWorldCounterFilename)).incrementIndex()
        if self.lastSimulation:
            self.simulationQuit(0)
        else:
            newIndex = self.indexFileManager.incrementIndex()
            self.worldLoad(self.simulationFileManager.filenameAtLine(newIndex))

    def run(self):
        """Supervisor run function."""

        basicTimeStep = int(self.getBasicTimeStep())
        if self.isParserTest:
            if not self.initParserTest():
                self.loadNextWorld()
                return
        else:
            receiver = self.getDevice("ts_receiver")
            receiver.enable(basicTimeStep)

        # 30 seconds before executing the next world, 60 seconds for the robot_window_html test
        delay = 60 if self.currentSimulationFilename.endswith('/robot_window_html.wbt') else 30
        if sys.platform == "darwin":
            # Longer timeout on MacOS because Webots takes longer to start there during CI.
            delay *= 10
        timeout = time.time() + delay
        # time for the message expected by a parser test to be found in what Webots printed, which is only spent when
        # the message is missing: 10 seconds, 30 seconds on macOS where the other delays are longer too
        self.parserTestDeadline = time.time() + (30 if sys.platform == "darwin" else 10)

        running_controllers_pid = []
        test_started = False

        self.parserTestStepCount = 0
        while self.step(basicTimeStep) != -1:
            testCompleted = False
            if self.isParserTest:
                self.parserTestStepCount = self.parserTestStepCount + 1
                if self.parserTestStepCount > 5 and self.assessParserTest():
                    testCompleted = True
                    print("testCompleted " + str(testCompleted))
            else:
                # wait for controllers start or termination messages
                while receiver.getQueueLength() > 0:
                    data = receiver.getString()
                    dataList = data.split(' ')
                    if dataList[0] == 'ts':
                        if dataList[1] == '1':
                            if dataList[2] not in running_controllers_pid:
                                running_controllers_pid.append(dataList[2])
                                test_started = True
                        elif dataList[2] in running_controllers_pid:
                            running_controllers_pid.remove(dataList[2])
                    receiver.nextPacket()
                testCompleted = test_started and \
                    len(running_controllers_pid) == 0

            if testCompleted:
                self.loadNextWorld()
                return
            elif time.time() > timeout:
                self.describeTimeout()
                self.outputFileManager.write(
                    'FAILURE with ' + self.currentSimulationFilename +
                    ': Timeout the results file has not been written ' +
                    'quickly enough\n'
                )
                self.loadNextWorld()
                return


controller = TestSuite()
controller.run()
