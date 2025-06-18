# Copyright 2024 Addverb Technologies.
import logging.handlers
import os
import sys
import ast
import json
import logging
import datetime
import pickle
import itertools
cr = os.getcwd() + "/network"
sys.path.append(cr)
sys.dont_write_bytecode = True
from typing import Optional, List
from .communication import pycr_pb2_grpc
from scenarioCreation.Scenario import scScenario
from mathTools.ConflictResolver import mtConflictResolver 
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from colorama import Fore
from google.protobuf.json_format import MessageToJson
from time import time
import copy

class nwPyServicer(pycr_pb2_grpc.pyConflictResolverServicer):
    def __init__(self, params):
        self.mParams = params
        self.mVerbose = self.mParams["verbose"]
        self.mMapFilePath = self.mParams["mapFilePath"]
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mFootPrintLibFile = self.mParams["footPrintLibName"]
        self.mForceFootPrintFile = self.mParams["forceFootPrintFileName"]
        self.mForcedZoneConstraintsFile = self.mParams["forcedZoneConstraintsFileName"]
        self.mForcedPathConstraintsFile = self.mParams["forcedPathConstraintsFileName"]
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"] 
        self.mKnownRobotTypes = self.mParams["robotTypes"]
        self.mPrintConsole = self.mParams["printConsole"]
        self.mLogData = self.mParams["logData"]
        self.mAgentStartDict = {}
        
        self.mListOfAgentIds = [] 
        self.mListOfAgentTypes = []
        self.mConflictResolver: Optional[mtConflictResolver] = None
        self.mScene: Optional[scScenario] = None
        self.mFootPrintViolateChecker: Optional[mtFootPrintViolateCheck] = None
        
        self.mTotalTimeArr = []
        self.mGlobalShortestPathNames = []
        self.mGlobalPathNames = []
        self.mGlobalOrientationPathInfo = []
        self.mUseExtendedSafetyAtEnd = []
        self.mHybridPathNames = []

        self.mListOfRobotYaw = []
        self.mReservedPathIndices = []
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mForceFootPrintNodesSet = {}
        self.mForcedZonesSet = {}
        self.mForcedPathsList = {}
        self.mDeadlockPairs = {}
        self.mDeadlocks = []
        self.mNRDReasons = []
        self.mReassignedGoalDict = {}
        self.mFootPrintViolatedLib = {}
        self.mAgentPresentDict = {}
        self.mZoneSolutionDict = {}
        self.mAgentPresentDictCleared = False

        self.mRequestReplyLogger = None
        self.mTerminalLogger = None
        self.mRequestTimeStamp = None
        self.mStartTimeStamp = datetime.datetime.now().isoformat(timespec='seconds').replace('T', ' ').replace(':', '_')
        os.makedirs('logs', exist_ok=True)
        os.makedirs('logs/' + self.mStartTimeStamp)
        self.nwSetupLoggers()
        self.nwInitializeScene()
        self.nwInitializeFootPrintLib()
        self.nwSaveParams()

        if not self.mLogData:
            self.nwPrint("Logging data is off!", "", True, True)

    from .GetReservation import getReservation, nwBuildReply, nwProcessReceivedData
    from .GoalReassignment import reassignGoal
    
    def nwPrint(self, text, timeStamp="", overridePrint = False, critical = False, warning = False):
        """Print and/or log 

        Args:
            text (str): _description_
            overridePrint (bool, optional): Override terminal print. Defaults to False.
            critical (bool, optional): Changes print color to red. Defaults to False.
        """
        if timeStamp == "":
            timeStamp = datetime.datetime.now().isoformat(timespec='milliseconds').replace('T', ' ')
        textToShow = timeStamp + "\t" + "[PyServicer]: " + text
        if self.mPrintConsole or overridePrint:
            if warning:
                print(Fore.YELLOW + textToShow)
            elif not critical:
                print(Fore.LIGHTBLUE_EX + textToShow)
            else:
                print(Fore.RED + textToShow)
        self.mTerminalLogger.info(textToShow)

    def nwResetVariables(self):
        """Reset variables
        """
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mListOfAgentIds = []
        self.mGlobalShortestPathNames = []
        self.mGlobalPathNames = []
        self.mGlobalOrientationPathInfo = []
        self.mDeadlockPairs = {}
        self.mDeadlocks = []
        self.mNRDReasons = []
        self.mReassignedGoalDict = {}
        self.mListOfRobotYaw = []
        self.mAgentStartDict = {}
        self.mZoneSolutionDict = {}

    def nwInitializeScene(self):
        """Initialize scene
        """
        self.mScene = scScenario(mapFilePath=self.mMapFilePath)
        self.mScene.scPopulateGraphDataStructures()
    
    def nwInitializeFootPrintLib(self):
        """Initialize footprint library
        """
        startTime = time()
        if self.mIncorporateFootprint:
            if self.mRunFootPrintChecker:
                self.nwPrint("Footprint library build started!")
                self.mFootPrintViolateChecker = mtFootPrintViolateCheck(
                                                graph=self.mScene.mGraph,
                                                params=self.mParams)

                # Run checker
                self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
                self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
                self.nwPrint("Footprint library build and load success (s): " + str(round(time() - startTime, 2)))
            else:
                self.nwPrint("Footprint library reading started!")
                with open(self.mFootPrintLibFile + ".json", 'r') as f:
                    data = json.load(f)
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())
                    self.mFootPrintViolatedLib = frozenset(convertedKeys)
                    self.nwPrint("Footprint library read and load success (s): "+ str(round(time() - startTime, 2)))
            
            startTime = time()
            if os.path.exists("config/" + self.mForceFootPrintFile + ".json"):
                with open("config/" + self.mForceFootPrintFile + ".json", 'r') as f:
                    data = json.load(f)

                    # Convert string keys to tuples
                    convertedKeys = []
                    for key in data.keys():
                        nodePair = key.split()
                        convertedKeys.append((nodePair[0], nodePair[1]))

                    # Store them in a frozenset
                    self.mForceFootPrintNodesSet = frozenset(convertedKeys)
                    self.nwPrint("Force footprint nodes load success " + str(round(time() - startTime, 2)) + "s")
            
            startTime = time()
            if os.path.exists("config/" + self.mForcedZoneConstraintsFile + ".json"):
                with open("config/" + self.mForcedZoneConstraintsFile + ".json", mode = 'r') as f:

                    data = json.load(f)

                    # Convert the keys to tuples, and store them in a list
                    convertedKeys = []
                    for key in data.keys():
                        zones = key.split()
                        for zoneI in zones:
                            for zoneJ in zones:
                                if zoneI == zoneJ:
                                    continue
                                convertedKeys.append((zoneI, zoneJ))
                    
                    # Store them in a frozenset
                    self.mForcedZonesSet = frozenset(convertedKeys)
                    self.nwPrint("Forced-Zones load success " + str(round(time() - startTime, 2)) + "s")

            startTime = time()
            if os.path.exists("config/" + self.mForcedPathConstraintsFile + ".json"):
                with open("config/" + self.mForcedPathConstraintsFile + ".json", mode = 'r') as f:

                    data = json.load(f)

                    # Convert the keys to tuples, and store them in a list
                    convertedKeys = []
                    # for key in data.keys():
                    #     paths = key.split()
                    #     convertedKeys.append((paths[0].split(','), paths[1].split(',')))
                    
                    # self.mForcedPathsList = convertedKeys
                    # self.nwPrint("Forced-Paths load success " + str(round(time() - startTime, 2)) + "s")            

                    for key, value in data.items():

                        paths = key.split()
                        path1 = paths[0].split(',')
                        path2 = paths[1].split(',')

                        mode1 = value[0]
                        mode2 = value[1]
                        direction1 = 1
                        direction2 = 1

                        if len(value) >= 4:
                            direction1 = value[2]
                            direction2 = value[3]

                        paths1 = []
                        if mode1 == 1:
                            paths1.append(path1)
                            if (direction1 == -1):
                                pathReverse = copy.deepcopy(path1)
                                pathReverse.reverse()
                                paths1.append(pathReverse)
                        elif mode1 == 2:
                            for i in range(1, len(path1) + 1):
                                paths1.append(path1[:i])
                                if direction1 == -1:
                                    pathReverse = copy.deepcopy(path1[:i])
                                    pathReverse.reverse()
                                    paths1.append(pathReverse)
                        elif mode1 == 3:
                            for i in range(0, len(path1)):
                                paths1.append(path1[i:len(path1)])
                                if direction1 == -1:
                                    pathReverse = copy.deepcopy(path1[i:len(path1)])
                                    pathReverse.reverse()
                                    paths1.append(pathReverse)
                        elif mode1 == 4:
                            for k in range(1, len(path1) + 1):
                                paths1.append(path1[:k])
                                paths1.append(path1[k-1:len(path1)])
                                if direction1 == -1:
                                    pathReverse1 = copy.deepcopy(path1[:k])
                                    pathReverse2 = copy.deepcopy(path1[k-1:len(path1)])
                                    pathReverse1.reverse()
                                    pathReverse2.reverse()
                                    paths1.append(pathReverse1)
                                    paths1.append(pathReverse2)
                        elif mode1 == 5:
                            n = len(path1)
                            for i in range(n):
                                for j in range(i + 1, n + 1):
                                    paths1.append(path1[i:j])
                                    if j - i > 1 and direction1 == -1:
                                        pathReverse = copy.deepcopy(path1[i:j])
                                        paths1.append(pathReverse)
                        else:
                            paths1.append(path1)
                        
                        paths2 = []
                        if mode2 == 1:
                            paths2.append(path2)
                            if (direction2 == -1):
                                pathReverse = copy.deepcopy(path2)
                                pathReverse.reverse()
                                paths2.append(pathReverse)
                        elif mode2 == 2:
                            for i in range(1, len(path2) + 1):
                                paths2.append(path2[:i])
                                if direction2 == -1:
                                    pathReverse = copy.deepcopy(path2[:i])
                                    pathReverse.reverse()
                                    paths2.append(pathReverse)
                        elif mode2 == 3:
                            for i in range(0, len(path2)):
                                paths2.append(path2[i:len(path2)])
                                if direction2 == -1:
                                    pathReverse = copy.deepcopy(path2[i:len(path2)])
                                    pathReverse.reverse()
                                    paths2.append(pathReverse)
                        elif mode2 == 4:
                            for k in range(1, len(path2) + 1):
                                paths2.append(path2[:k])
                                paths2.append(path2[k-1:len(path2)])
                                if direction2 == -1:
                                    pathReverse1 = copy.deepcopy(path2[:k])
                                    pathReverse2 = copy.deepcopy(path2[k-1:len(path2)])
                                    pathReverse1.reverse()
                                    pathReverse2.reverse()
                                    paths2.append(pathReverse1)
                                    paths2.append(pathReverse2)
                        elif mode2 == 5:
                            n = len(path2)
                            for i in range(n):
                                for j in range(i + 1, n + 1):
                                    paths2.append(path2[i:j])
                                    if j - i > 1 and direction1 == -1:
                                        pathReverse = copy.deepcopy(path2[i:j])
                                        paths2.append(pathReverse)
                        else:
                            paths2.append(path2)
                        
                        
                        for combination in itertools.product(paths1, paths2):
                            convertedKeys.append(combination)
                    
                    self.mForcedPathsList = convertedKeys
                    self.nwPrint("Forced-Paths load success " + str(round(time() - startTime, 2)) + "s")

    
    def nwSaveParams(self):
        """Save Params.
        """
        self.nwPrint("Please wait. Saving the params just for once!", "", True)
        with open('logs/'+ self.mStartTimeStamp + '/Params_' + self.mStartTimeStamp + ".pickle", 'wb') as file:
            pickle.dump(self.mParams, file) 
        self.nwPrint("Params saved!")

    def nwSetupLoggers(self):
        """Setup loggers
        """
        maxSizeBytes = self.mParams["maximumLogSize"]*1024*1024 # 50 MB
        maxFiles = self.mParams["maximumLogFiles"]
        # Set up RotatingFileHandler for request/reply
        requestLogFile = 'logs/'+ self.mStartTimeStamp + '/Reservation_' + self.mStartTimeStamp + '.json'
        self.mRequestReplyLogger = logging.getLogger("RequestLogger")
        handler = logging.handlers.RotatingFileHandler(requestLogFile, maxBytes=maxSizeBytes, backupCount=maxFiles)
        handler.setFormatter(logging.Formatter('%(message)s'))  # Define log format if needed
        self.mRequestReplyLogger.addHandler(handler)
        self.mRequestReplyLogger.setLevel(logging.INFO)

        # Set up RotatingFileHandler for terminal prints
        terminalLogFile = 'logs/'+ self.mStartTimeStamp + '/gRPC_' + self.mStartTimeStamp + '.log'
        self.mTerminalLogger = logging.getLogger("TerminalLogger")
        handler = logging.handlers.RotatingFileHandler(terminalLogFile, maxBytes=maxSizeBytes, backupCount=maxFiles)
        handler.setFormatter(logging.Formatter('%(message)s'))  # Define log format if needed
        self.mTerminalLogger.addHandler(handler)
        self.mTerminalLogger.setLevel(logging.INFO)
        
    async def nwAsyncLogRequestReply(self, request, reply):
        """Asynchronously logs the provided reply data to a file."""
        requestJson = MessageToJson(request)
        replyJson = MessageToJson(reply)
        combinedJson = {
            'request': json.loads(requestJson),     # Convert JSON string to dictionary
            'reply': json.loads(replyJson),         # Convert JSON string to dictionary
            'timestamp': self.mRequestTimeStamp,
            'zoneSolution': self.mZoneSolutionDict
        }
        self.mRequestReplyLogger.info(json.dumps(combinedJson))

