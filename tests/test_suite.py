#!/usr/bin/env python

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

"""Test suite."""

import sys
import os
import shutil
import platform
import datetime
import getpass
import glob
import subprocess
import threading
import time
import multiprocessing
import argparse
import atexit
import socket
import contextlib

from command import Command
from cache.cache_environment import update_cache_urls

is_ubuntu_22_04 = False
if sys.platform == 'linux':
    try:
        with open('/etc/os-release') as releaseInfo:
            for var in releaseInfo.readlines():
                var = var.strip()
                if var.startswith('VERSION_ID'):
                    is_ubuntu_22_04 = var == 'VERSION_ID="22.04"'
                    break
    except OSError:
        print('WARNING: /etc/os-release not found! Assuming not Ubuntu 22.04.')


# monitor failures
failures = 0
systemFailures = []
whitelist = ['ContextResult::kTransientFailure: Failed to send GpuChannelMsg_CreateCommandBuffer']
# whether a launch of Webots got as far as running a controller, and whether Webots turned out to be unable to do so
webotsHasStarted = False
webotsDoesNotStart = False
# parse arguments
parser = argparse.ArgumentParser(description='Test-suite command line options')
parser.add_argument('--nomake', dest='nomake', default=False, action='store_true', help='The controllers are not re-compiled.')
parser.add_argument('--no-ansi-escape', dest='ansi_escape', default=True, action='store_false', help='Disables ansi escape.')
parser.add_argument('--group', '-g', type=str, dest='group', default=[], help='Specifies which group of tests should be run.',
                    choices=['api', 'cache', 'other_api', 'physics', 'protos', 'parser', 'rendering'])
parser.add_argument('--performance-log', '-p', type=str, dest='performance_log', default="",
                    help='The name of the performance log file to use if you want to log performance.')
parser.add_argument('worlds', nargs='*', default=[])
args = parser.parse_args()

filesArguments = []
testGroups = []

# global files
testsFolderPath = os.path.dirname(os.path.abspath(__file__))
outputFilename = os.path.join(testsFolderPath, 'output.txt')
defaultProjectPath = os.path.join(testsFolderPath, 'default')
supervisorControllerName = 'test_suite_supervisor'
tempWorldCounterFilename = os.path.join(testsFolderPath, 'world_counter.txt')
webotsStdOutFilename = os.path.join(testsFolderPath, 'webots_stdout.txt')
webotsStdErrFilename = os.path.join(testsFolderPath, 'webots_stderr.txt')
diagnosticsFolderPath = os.path.join(testsFolderPath, 'diagnostics')


class OutputMonitor:
    def __init__(self):
        self.command = None

    def monitorOutputFile(self, finalMessage):
        """Display the output file on the console."""
        self.command = Command(['tail', '-f', outputFilename], args.ansi_escape)
        self.command.run(expectedString=finalMessage, silent=False)


def setupWebots():
    """Find webots binary thanks to WEBOTS_HOME."""
    os.putenv('WEBOTS_TEST_SUITE', 'TRUE')
    os.putenv('WEBOTS_EMPTY_PROJECT_PATH', defaultProjectPath)
    # where a test that fails saves what its cameras, range-finders and lidars measure
    os.putenv('TEST_SUITE_DIAGNOSTICS_PATH', diagnosticsFolderPath)

    if sys.platform == 'win32':
        webotsFullPath = os.path.join(os.path.normpath(os.environ['WEBOTS_HOME']), 'msys64', 'ucrt64', 'bin', 'webots.exe')
    elif sys.platform == 'darwin':
        webotsFullPath = os.path.join(os.path.normpath(os.environ['WEBOTS_HOME']), 'Contents', 'MacOS', 'webots')
    else:
        webotsBinary = 'webots'
        if 'WEBOTS_HOME' in os.environ:
            webotsFullPath = os.path.join(os.path.normpath(os.environ['WEBOTS_HOME']), webotsBinary)
        else:
            webotsFullPath = os.path.join('..', '..', webotsBinary)
        if not os.path.isfile(webotsFullPath):
            sys.exit('Error: ' + webotsBinary + ' binary not found')
        webotsFullPath = os.path.normpath(webotsFullPath)

    if 'WEBOTS_HOME' in os.environ:
        webotsEmptyWorldPath = os.path.join(os.path.normpath(os.environ['WEBOTS_HOME']), 'resources', 'projects', 'worlds',
                                            'empty.wbt')
    else:
        webotsEmptyWorldPath = os.path.join(testsFolderPath, '..', 'resources', 'projects', 'worlds', 'empty.wbt')

    command = Command([webotsFullPath, '--version'])
    command.run()
    if command.returncode != 0:
        raise RuntimeError('Error when getting the Webots version: ' + command.output)
    try:
        webotsVersion = command.output.replace('\n', ' ').split(' ')[2].split('.')
    except IndexError:
        raise RuntimeError('Cannot parse Webots version: ' + command.output)

    command = Command([webotsFullPath, '--sysinfo'])
    command.run()
    if command.returncode != 0:
        raise RuntimeError('Error when getting the Webots information of the system: ' + command.output)
    webotsSysInfo = command.output.split('\n')

    return webotsFullPath, webotsVersion, webotsSysInfo, webotsEmptyWorldPath


def resetIndexFile(indexFilename):
    """Create the index file."""
    file = open(indexFilename, 'w')
    file.write('0\n')
    file.close()


def formatString(s):
    """Add a predefined number of spaces after the ':' character."""
    try:
        index = s.index(': ')
        s0 = '{:<20}'.format(s[0:index])
        s0 += s[index:]
        return s0
    except ValueError:  # can be thrown by string.index()
        return s


def resetOutputFile():
    """Create the output file."""
    file = open(outputFilename, 'w')
    file.write(formatString('Webots binary: ' + webotsFullPath) + '\n')
    file.write(formatString('Webots version: ' + str(webotsVersion)) + '\n')
    file.write(formatString(
        'Operating System: ' + platform.platform() +
        ' [' + platform.machine() + '] ' + platform.processor() +
        ' (' + platform.node() + ')') + '\n'
    )
    file.write(formatString('Date: ' + datetime.datetime.now().ctime()) + '\n')
    file.write(formatString('Tester: ' + getpass.getuser()) + '\n')
    for line in webotsSysInfo:
        file.write(formatString(line) + '\n')
    file.close()


def appendToOutputFile(txt):
    """Append txt to output file."""
    file = open(outputFilename, 'a')
    file.write(txt)
    file.close()


def executeMake():
    """Execute 'make release' to ensure every controller/plugin is compiled."""
    curdir = os.getcwd()
    os.chdir(testsFolderPath)
    command = Command(['make', 'release', '-j%d' % multiprocessing.cpu_count()])
    command.run(silent=False)
    os.chdir(curdir)
    if command.returncode != 0:
        raise RuntimeError('Error when executing the Make command')


def generateWorldsList(groupName):
    """Generate the list of worlds to run."""
    worldsList = []
    # generate the list from the arguments
    if filesArguments:
        for file in filesArguments:
            if (os.sep + 'tests' + os.sep + groupName + os.sep) in file:
                worldsList.append(file)

    # generate the list from 'ls worlds/*.wbt'
    else:
        filenames = glob.glob(os.path.join(testsFolderPath, groupName, 'worlds', '*.wbt'))

        # remove the generic name
        for filename in filenames:
            if filename.endswith('test_suite'):
                filenames.remove(filename)

        # alphabetical order
        filenames.sort()

        # to file
        for filename in filenames:
            # speaker test not working on github action because of missing sound drivers
            # robot window test cannot open a browser for the robot window in a headless environment
            #       on non-mac operating systems
            # billboard test not working in macos GitHub Action environment
            # billboard and robot window not working on windows GitHub Action environment.
            if (not filename.endswith('_temp.wbt') and
                    not ('GITHUB_ACTIONS' in os.environ and (
                        filename.endswith('speaker.wbt') or
                        filename.endswith('local_proto_with_texture.wbt') or
                        (filename.endswith('billboard.wbt') and sys.platform == 'darwin') or
                        (filename.endswith('billboard.wbt') and sys.platform == 'win32') or
                        (filename.endswith('robot_window_html.wbt') and sys.platform == 'linux') or
                        (filename.endswith('robot_window_html.wbt') and sys.platform == 'win32')
                    ))):
                worldsList.append(filename)

    return worldsList


def hasWebotsStarted():
    """Tell whether the Webots under test got as far as running a controller."""
    if os.path.getsize(webotsStdOutFilename) > 0:  # the test suite supervisor prints the world it runs
        return True
    # the parser tests empty the stdout file after each world, but the worlds they complete are counted
    with open(tempWorldCounterFilename) as file:
        return file.read().strip() not in ('', '0')


def describeStuckWebots(pid, name):
    """On macOS, show what a Webots that has to be terminated is doing.

    Its processes, its network connections and the call stacks of its threads are printed. The complete sample of the
    call stacks and a screenshot are saved in the diagnostics folder.
    """
    if sys.platform != 'darwin':
        return

    def output(command):
        try:
            return subprocess.run(command, capture_output=True, text=True, errors='replace', timeout=120).stdout
        except (OSError, subprocess.SubprocessError):
            return ''

    try:
        # Webots and its controllers are in a process group of their own, the background Webots is in ours
        groups = [str(os.getpgid(pid)), str(os.getpgid(0))]
    except ProcessLookupError:
        return
    os.makedirs(diagnosticsFolderPath, exist_ok=True)
    prefix = os.path.join(diagnosticsFolderPath, f'{name}_{pid}_')

    print(f'\nWebots (process {pid}) is about to be terminated. Processes of the test suite:', flush=True)
    for line in output(['ps', '-axo', 'pid,ppid,pgid,etime,pcpu,rss,command']).splitlines():
        fields = line.split()
        if len(fields) > 2 and (fields[0] == 'PID' or fields[2] in groups):
            print(line, flush=True)

    print('\nNetwork connections of Webots:\n' + output(['lsof', '-nP', '-a', '-p', str(pid), '-i']), flush=True)

    sampleFilename = prefix + 'sample.txt'
    for sample in (['sample'], ['sudo', '-n', 'sample']):  # sampling a process may require administrator rights
        output(sample + [str(pid), '5', '-file', sampleFilename])
        if os.path.exists(sampleFilename):
            break
    try:
        with open(sampleFilename, errors='replace') as file:
            content = file.read()
    except OSError:
        content = ''
    # the rest of the file mostly lists the loaded libraries
    callGraph = content.partition('Call graph:')[2].partition('Total number in stack')[0].splitlines()
    print('Call stacks of Webots, sampled during 5 seconds:', flush=True)
    print('\n'.join(callGraph[:800]) if callGraph else 'not available', flush=True)

    output(['screencapture', '-x', prefix + 'screen.png'])


def keepWebotsLogs(name, outputSize):
    """Copy the logs of Webots to the diagnostics folder if failures were reported since the output file had this size.

    Otherwise, they are lost at the next launch of Webots.
    """
    with open(outputFilename, 'rb') as file:
        file.seek(outputSize)
        if b'FAILURE' not in file.read():
            return
    for filename in (webotsStdOutFilename, webotsStdErrFilename):
        shutil.copyfile(filename, os.path.join(diagnosticsFolderPath, name + '_' + os.path.basename(filename)))


def annotateFailures(groupName):
    """On GitHub, list the failures of a group of tests in an annotation of the workflow run.

    The annotations are displayed on the page of the run: the failures can be read there without searching the job log.
    """
    if 'GITHUB_ACTIONS' not in os.environ or 'WREN_GL_DIAGNOSTIC' in os.environ:  # TEMPORARY: see annotateVariant
        return
    with open(outputFilename, errors='replace') as file:
        lines = file.read().partition('### ' + groupName + ' test')[2].splitlines()
    failed = [line[:200] for line in lines if line.startswith('FAILURE')]
    if not failed:
        return
    annotate('error', f'{len(failed)} failures in the {groupName} tests on {sys.platform}', '\n'.join(failed))


def annotate(level, title, message):
    """Add an annotation to the workflow run on GitHub."""
    for character, code in (('%', '%25'), ('\r', '%0D'), ('\n', '%0A')):  # as required in a workflow command
        message = message.replace(character, code)
    # in a single write, so that the lines printed by the thread monitoring the output file cannot split it
    sys.stdout.write(f'\n::{level} title={title}::{message}\n')
    sys.stdout.flush()


def annotateVariant():
    """TEMPORARY: summarize in a single annotation a run with the rendering variant named in WREN_GL_DIAGNOSTIC."""
    variant = os.environ.get('WREN_GL_DIAGNOSTIC')
    if 'GITHUB_ACTIONS' not in os.environ or not variant:
        return
    with open(outputFilename, errors='replace') as file:
        lines = file.read().splitlines()
    failed = [line[:160] for line in lines if line.startswith('FAILURE')]
    passed = [line[4:] for line in lines if line.startswith('OK: ')]
    annotate('error' if failed else 'notice', f'variant {variant}: {len(failed)} failures, {len(passed)} OK',
             '\n'.join(failed + ['OK: ' + ' '.join(passed)]))


def runGroupTest(groupName, firstSimulation, worldsCount, failures):
    global webotsHasStarted, webotsDoesNotStart

    if not os.path.exists(firstSimulation):
        return

    outputSize = os.path.getsize(outputFilename)

    # clear stdout and stderr files
    open(webotsStdErrFilename, 'w').close()
    open(webotsStdOutFilename, 'w').close()

    # init temporary world counter file
    tempFile = open(tempWorldCounterFilename, 'w')
    tempFile.write('0')
    tempFile.close()

    indexFilename = os.path.join(testsFolderPath, groupName, 'worlds_index.txt')
    resetIndexFile(indexFilename)

    testFailed = False

    # Here is an example to run webots in gdb and display the stack
    # when it crashes.
    # this is particularly useful to debug on the jenkins server
    #  command = Command(['gdb', '-ex', 'run', '--args', webotsFullPath + '-bin',
    #                    firstSimulation, '--mode=fast', '--no-rendering', '--minimize'])
    #  command.run(silent = False)

    webotsArguments = [webotsFullPath, firstSimulation]
    webotsArguments += ['--mode=fast', '--stdout', '--stderr', '--batch', '--no-rendering', '--minimize']
    if args.performance_log:
        webotsArguments += [f'--log-performance={args.performance_log}']
    if groupName == 'cache':
        webotsArguments += ['--clear-cache']
    command = Command(webotsArguments)

    # redirect stdout and stderr to files
    timeoutMinutes = 10
    startTimeoutMinutes = timeoutMinutes
    if sys.platform == "darwin":
        # Longer timeout on MacOS because Webots takes longer to start there during CI.
        timeoutMinutes = 60
        # However, a Webots that has not run any controller after 15 minutes is stuck: there is no point in waiting more.
        startTimeoutMinutes = 15
    command.runTest(timeout=startTimeoutMinutes * 60, forceTermination=False)
    started = hasWebotsStarted()
    if command.isTimeout and started and timeoutMinutes > startTimeoutMinutes:
        command.waitTest((timeoutMinutes - startTimeoutMinutes) * 60)
    if command.isTimeout:
        describeStuckWebots(command.mainProcess.pid, groupName)
        command.stopMainProcess()
        # a Webots that is stuck at its first launch will be stuck at the next ones too
        webotsDoesNotStart = not started and not webotsHasStarted
    webotsHasStarted = webotsHasStarted or started

    if command.isTimeout or command.returncode != 0:
        if command.isTimeout:
            failures += 1
            appendToOutputFile(
                'FAILURE: Webots has been terminated by the test suite script\n')
            if webotsDoesNotStart:
                appendToOutputFile('Webots did not get as far as running a controller: the remaining tests are skipped\n')
        else:
            failures += 1
            appendToOutputFile(
                f'FAILURE: "{webotsArguments}" exits abnormally with this error code: ' + str(command.returncode) + '\n')
        testFailed = True
    else:
        # check count of executed worlds
        tempFile = open(tempWorldCounterFilename)
        counterString = tempFile.read()
        tempFile.close()
        if int(counterString) < worldsCount:
            testFailed = True
            appendToOutputFile('FAILURE: Some tests have not been executed\n')
            appendToOutputFile('- expected number of worlds: %d\n' % (worldsCount))
            appendToOutputFile('- number of worlds actually tested: %s)\n' % (counterString))
        else:
            lines = open(webotsStdErrFilename, 'r').readlines()
            # There should be a warning about needing to use port 1235 instead of 1234
            # because we started another webots in the background.
            foundWarning = False
            # The parser tests clear the stderr file, so don't try to find the warning in them.
            if groupName == "parser":
                foundWarning = True
            for line in lines:
                if 'Failure' in line:
                    # check if it should be ignored
                    if not any(item in line for item in whitelist):
                        failures += 1
                        systemFailures.append(line)
                if '1234' in line and '1235' in line:
                    foundWarning = True
            if not foundWarning:
                failures += 1
                appendToOutputFile("FAILURE: Webots listened on a port that was in use.\n")
                if backgroundWebots.poll() is not None:
                    appendToOutputFile(
                        f'Background webots process has unexpectedly stopped with status code {backgroundWebots.returncode}!\n')
                    appendToOutputFile("Background webots stdout was:\n")
                    appendToOutputFile(backgroundWebots.stdout.read())
                    appendToOutputFile("\nBackground webots stderr was:\n")
                    appendToOutputFile(backgroundWebots.stderr.read())

                testFailed = True

    if testFailed:
        appendToOutputFile('\nWebots complete STDOUT log:\n')
        with open(webotsStdOutFilename) as f:
            for line in f:
                appendToOutputFile(line)
        appendToOutputFile('\nWebots complete STDERR log:\n')
        with open(webotsStdErrFilename) as f:
            for line in f:
                appendToOutputFile(line)
                if '(core dumped)' in line:
                    seg_fault_line = line[0:line.find(' Segmentation fault')]
                    pid = int(seg_fault_line[seg_fault_line.rfind(' ') + 1:])
                    core_dump_file = '/tmp/core_webots-bin.' + str(pid)
                    if os.path.exists(core_dump_file):
                        appendToOutputFile(subprocess.check_output([
                            'gdb', '--batch', '--quiet', '-ex', 'bt', '-ex',
                            'quit', '../bin/webots-bin', core_dump_file
                        ]))
                        os.remove(core_dump_file)
                    else:
                        appendToOutputFile(
                            'Cannot get the core dump file: "%s" does not exist.' % core_dump_file
                        )

    # a launch of Webots for a single world is named after this world
    world = '' if worldsCount > 1 else '_' + os.path.splitext(os.path.basename(firstSimulation))[0]
    keepWebotsLogs(groupName + world, outputSize)


for file in args.worlds:
    if not os.path.exists(file):
        exit(f'File not found: "{file}"')
    if not os.path.isfile(file):
        exit(f'"{file}" is not a file')
    filesArguments.append(os.path.abspath(file))

if args.group:
    testGroups = [str(args.group)]
else:
    testGroups = ['api', 'cache', 'other_api', 'physics', 'protos', 'parser', 'rendering']

if sys.platform == 'win32' and 'parser' in testGroups:
    testGroups.remove('parser')  # this one doesn't work on Windows

if not args.nomake:
    executeMake()
webotsFullPath, webotsVersion, webotsSysInfo, webotsEmptyWorldPath = setupWebots()
resetOutputFile()
shutil.rmtree(diagnosticsFolderPath, ignore_errors=True)
os.makedirs(diagnosticsFolderPath, exist_ok=True)

finalMessage = 'Test suite complete'
outputMonitor = OutputMonitor()
thread = threading.Thread(target=outputMonitor.monitorOutputFile, args=[finalMessage])
thread.start()

# Run a copy of Webots in the background to ensure doing so doesn't cause any tests to fail and start the empty project.
backgroundWebots = subprocess.Popen([webotsFullPath, "--mode=pause", "--no-rendering", "--minimize", "--stdout", "--stderr",
                                    webotsEmptyWorldPath], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
atexit.register(subprocess.Popen.terminate, self=backgroundWebots)
# Wait until we can actually connect to it, trying 10 times.
retries = 0
error = None
while retries < 10:
    try:
        with contextlib.closing(socket.socket(socket.AF_INET, socket.SOCK_STREAM)) as sock:
            sock.settimeout(1)
            sock.connect(("127.0.0.1", 1234))
            break
    except socket.error as e:
        error = e
        retries += 1
        time.sleep(1)
if retries == 10:
    raise error

for groupName in testGroups:
    if webotsDoesNotStart:
        break

    if groupName == 'cache':
        update_cache_urls()  # setup new environment

    testFailed = False

    appendToOutputFile('\n### ' + groupName + ' test\n\n')

    supervisorTargetDirectory = os.path.join(testsFolderPath, groupName, 'controllers', supervisorControllerName)
    if not os.path.exists(supervisorTargetDirectory):
        os.makedirs(supervisorTargetDirectory)
    shutil.copyfile(
        os.path.join(defaultProjectPath, 'controllers', supervisorControllerName, supervisorControllerName + '.py'),
        os.path.join(supervisorTargetDirectory, supervisorControllerName + '.py')
    )

    worldsFilename = os.path.join(testsFolderPath, groupName, 'worlds.txt')
    worldsCount = 0
    worldsList = generateWorldsList(groupName)
    if groupName == "cache":
        for world in worldsList:
            if webotsDoesNotStart:
                break

            # restart Webots after each "cache" test
            with open(worldsFilename, 'w') as f:
                f.write(world + '\n')

            runGroupTest(groupName, world, 1, failures)
    elif worldsList:
        with open(worldsFilename, 'w') as f:
            for world in worldsList:
                f.write(world + '\n')

        runGroupTest(groupName, worldsList[0], len(worldsList), failures)

    annotateFailures(groupName)

    # undo changes (to avoid generating useless diffs)
    if groupName == 'cache':
        update_cache_urls(True)

if len(systemFailures) > 0:
    appendToOutputFile('\nSystem Failures:\n')
    for message in systemFailures:
        appendToOutputFile(message)

appendToOutputFile('\n' + finalMessage + '\n')

time.sleep(1)
if outputMonitor.command.isRunning():
    outputMonitor.command.terminate(force=True)

with open(outputFilename, 'r') as file:
    content = file.read()
    failures += content.count('FAILURE')

annotateVariant()  # TEMPORARY

sys.exit(failures)
