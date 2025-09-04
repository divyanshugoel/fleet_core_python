# Copyright 2024 Addverb Technologies.
import logging.handlers
import os
import threading
import requests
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
from typing import Optional, List, Dict
from .communication import pycr_pb2_grpc
from scenarioCreation.Scenario import scScenario
from mathTools.ConflictResolver import mtConflictResolver 
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from colorama import Fore
from google.protobuf.json_format import MessageToJson
from time import time
import time as time_module
import hashlib

class nwSceneSynchronizer:
    def __init__(self, fmsIP:str = "127.0.0.1", fmsPort:int = 7012,fmsRoutingKey:str = "", sceneHash=None):
        self.mFMSIP = fmsIP
        self.mFMSPort = fmsPort
        self.mFMSRoutingKey = fmsRoutingKey
        self.mSceneHash: Optional[str] = sceneHash
        self.mSceneData: str = ""
        print(f"IP: {self.mFMSIP} Port: {self.mFMSPort} RoutingKey: {self.mFMSRoutingKey}")

        # Retry settings.
        self._retryInterval = 5

    def _buildUrl(self, endpoint: str) -> str:
        if not self.mFMSRoutingKey:
            return f"http://{self.mFMSIP}:{self.mFMSPort}/fms/scene/{endpoint}"
        else:
            return f"http://{self.mFMSIP}:{self.mFMSPort}/{self.mFMSRoutingKey}/fms/scene/{endpoint}"

    def checkSceneChanged(self, blocking: bool = False):
        url = self._buildUrl("info")
        while True:
            try:
                request = requests.get(url)
                if request.status_code == 200:
                    response = request.json()
                    sceneHash = response["hash"]
                    if self.mSceneHash != sceneHash:
                        self.mSceneHash = sceneHash
                        return True
                    else:
                        return False
            except requests.exceptions.RequestException as e:
                print(f"[Error] Error checking scene hash :{e}")

            if not blocking:
                return False
            time_module.sleep(self._retryInterval)
        return False

    def getScene(self, blocking: bool = False):
        url = self._buildUrl("data")
        while True:
            try:
                request = requests.get(url)
                if request.status_code == 200:
                    response = request.json()
                    self.mSceneData = response["sceneData"]
                    return True
            except requests.exceptions.RequestException as e:
                print(f"[Error] Error checking scene hash :{e}")

            if not blocking:
                return False
            time_module.sleep(self._retryInterval)
        return False

class nwHashChecker:
    SCENE_HASH = "sceneHash"
    FOOTPRINTLIB_HASH = "footPrintLibHash"
    PARAMS_HASH = "paramsHash"
    def __init__(self, cacheFile: str = "config/.cache.json"):

        self.mCacheFile = cacheFile
        self.mCurrentHashes = {}
        self.mCachedHashes = self._loadCache()

    def _loadCache(self) -> Dict[str, str]:
        if os.path.exists(self.mCacheFile):
            with open(self.mCacheFile, "r") as f:
                return json.load(f)
        return {}

    def _saveCache(self):
        with open(self.mCacheFile, "w") as f:
            json.dump(self.mCurrentHashes, f, indent=4)

    def _hashFile(self, file_path: str) -> str:
        if not os.path.exists(file_path):
            return ""
        hasher = hashlib.sha256()
        with open(file_path, "rb") as f:
            while chunk := f.read(8192):
                hasher.update(chunk)
        return hasher.hexdigest()

    def _hashConfig(self, config):
        relevant = {
            "robotTypes": config.get("robotTypes", []),
            "robotDefinitions": {
                robot: config.get(robot, {}) for robot in config.get("robotTypes", [])
            }
        }
        json_string = json.dumps(relevant, sort_keys=True)
        return hashlib.sha256(json_string.encode('utf-8')).hexdigest()

    def setHashes(self, sceneHash: str = None, footPrintLibFile: str = None, params=None):
        if sceneHash is not None:
            self.mCurrentHashes[self.SCENE_HASH] = sceneHash
        if footPrintLibFile is not None:
            self.mCurrentHashes[self.FOOTPRINTLIB_HASH] = self._hashFile(footPrintLibFile)
        if params is not None:
            self.mCurrentHashes[self.PARAMS_HASH] = self._hashConfig(params)

    def updateHash(self, name: str, hashValue: str = None, filePath: str = None, config=None):
        if filePath:
            self.mCurrentHashes[name] = self._hashFile(filePath)
        elif hashValue is not None:
            self.mCurrentHashes[name] = hashValue
        elif config is not None:
            self.mCurrentHashes[name] = self._hashConfig(config)
        else:
            raise ValueError("Either value or file_path must be provided")

    def getCachedHash(self, name: str) -> str:
        return self.mCachedHashes.get(name)

    def isChanged(self, name: str) -> bool:
        current = self.mCurrentHashes.get(name)
        cached = self.mCachedHashes.get(name)
        return current != cached

    def shouldRecompute(self) -> bool:
        print("Current Hash: ",self.mCurrentHashes)
        print("Cached Hash: ",self.mCachedHashes)
        return any(self.isChanged(key) for key in self.mCurrentHashes)

    def finalize(self):
        self._saveCache()
        self.mCachedHashes = self.mCurrentHashes.copy()


class nwPyServicer(pycr_pb2_grpc.pyConflictResolverServicer):
    
    _CONFIG_DIR = "config"
    _CONFIG_FILE = os.path.join(_CONFIG_DIR, "ParamsReserveServicer.json")
    def __init__(self, params):

        self.mParams = params
        self.mVerbose = self.mParams["verbose"]
        self.mMapFilePath = self.mParams["mapFilePath"]
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mFootPrintLibFile = self._getJsonFile("footPrintLibName")
        self.mForcedFootPrintFile = self._getJsonFile("forceFootPrintFileName")
        self.mForcedZoneConstraintsFile = self._getJsonFile("forcedZoneConstraintsFileName")
        self.mForcedPathConstraintsFile = self._getJsonFile("forcedPathConstraintsFileName")
        self.mVariableNodeSafetyFile = self._getJsonFile("nodeVariableSafetyFileName")
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"]
        self.mKnownRobotTypes = self.mParams["robotTypes"]
        self.mPrintConsole = self.mParams["printConsole"]
        self.mLogData = self.mParams["logData"]
        self.mUseMapFile = self.mParams.get("useMapFile", True)

        if self.mParams.get("FMS"):
            self.mFMSIP = self.mParams["FMS"].get("IP", "127.0.0.1")
            self.mFMSRestPort = self.mParams["FMS"].get("restPort", 7012)
            self.mRoutingKey = self.mParams["FMS"].get("routingKey", "")
        else:
            self.mUseMapFile = True

        self.mAgentStartDict = {}

        self.mListOfAgentIds = []
        self.mListOfAgentTypes = []
        self.mConflictResolver: Optional[mtConflictResolver] = None
        self.mScene: Optional[scScenario] = None
        self.mFootPrintViolateChecker: Optional[mtFootPrintViolateCheck] = None

        self.mTotalTimeArr = []
        self.mShortestPathNames = []
        self.mShortestPathOrientationInfo = []
        self.mGlobalPathNames = []
        self.mGlobalPathOrientationInfo = []
        self.mPrevGlobalPathNames = {}
        self.mUseExtendedSafetyAtEnd = []
        self.mPrevGlobalPathChanged = {}
        self.mAgentPickedStatus = []

        self.mListOfRobotYaw = []
        self.mReservedPathIndices = []
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mForcedFootPrintNodesSet = {}
        self.mForcedZonesSet = {}
        self.mForcedPathsList = {}
        self.mConflictingPathsDict = {}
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

        self._sceneInitLock = threading.Lock()
        self._sceneReady = False

        self.mHashChecker = nwHashChecker()
        os.makedirs('logs', exist_ok=True)
        os.makedirs('logs/' + self.mStartTimeStamp)
        self.nwSetupLoggers()
        if self.mUseMapFile:
            self.nwInitializeScene()
            self.nwInitializeFootPrintLib()
        else:
            self.nwPrint("Using rest call to get map file")
            sceneHash = self.mHashChecker.getCachedHash(self.mHashChecker.SCENE_HASH)
            self.mSceneSyncer = nwSceneSynchronizer(self.mFMSIP, self.mFMSRestPort, self.mRoutingKey, sceneHash)
            self.nwSyncScene(blocking=True)
        self.nwSaveParams()
        self.nwSaveMap()


        if not self.mLogData:
            self.nwPrint("Logging data is off!", "", True, True)

    def _getJsonFile(self, key):
        return os.path.join(self._CONFIG_DIR, self.mParams[key] + ".json")

    def nwSyncScene(self, blocking=False):
        if self.mUseMapFile:
            return True
        if self._sceneInitLock.locked():
            self.nwPrint("Already initializing the scene", critical=True)
            return False

        isSceneChanged = self.mSceneSyncer.checkSceneChanged(blocking)
        isFirstLoad = self.mSceneSyncer.mSceneData == ""
        if isSceneChanged or isFirstLoad:
            with self._sceneInitLock:
                self._sceneReady = False
                if isSceneChanged:
                    self.nwPrint("Scene has changed. Re-syncing with FMS server")
                else:
                    self.nwPrint("Getting scene from FMS Server for the first time")

                self.mSceneSyncer.getScene(True)
                self.nwInitializeScene()
                self.mHashChecker.setHashes(self.mSceneSyncer.mSceneHash, self.mFootPrintLibFile, self.mParams)
                self.nwInitializeFootPrintLib(runFootPrintCheckerOverride=self.mHashChecker.shouldRecompute())
                self.mHashChecker.setHashes(self.mSceneSyncer.mSceneHash, self.mFootPrintLibFile, self.mParams)
                self.mHashChecker.finalize()
                self._sceneReady = True

        return self._sceneReady



    from .GetReservation import getReservation, nwBuildReply, nwProcessReceivedData
    from .GoalReassignment import reassignGoal

    def nwPrint(self, text, timeStamp="", overridePrint = False, critical = False, warning = False, noPrintOnTerminal = False):
        """Print and/or log

        Args:
            text (str): _description_
            overridePrint (bool, optional): Override terminal print. Defaults to False.
            critical (bool, optional): Changes print color to red. Defaults to False.
        """
        if timeStamp == "":
            timeStamp = datetime.datetime.now().isoformat(timespec='milliseconds').replace('T', ' ')
        if noPrintOnTerminal:
            textToShow = text
        else:
            textToShow = timeStamp + "\t" + "[PyServicer]: " + text
        if (self.mPrintConsole or overridePrint) and not noPrintOnTerminal:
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
        self.mShortestPathNames = []
        self.mShortestPathOrientationInfo = []
        self.mGlobalPathNames = []
        self.mGlobalPathOrientationInfo = []
        self.mDeadlockPairs = {}
        self.mDeadlocks = []
        self.mNRDReasons = []
        self.mReassignedGoalDict = {}
        self.mListOfRobotYaw = []
        self.mAgentStartDict = {}
        self.mZoneSolutionDict = {}
        self.mAgentPickedStatus = []

    def nwInitializeScene(self):
        """Initialize scene
        """
        if self.mUseMapFile:
            self.mScene = scScenario(mapFilePath=self.mMapFilePath)
        else:
            self.mScene = scScenario(mapJsonData=self.mSceneSyncer.mSceneData)
        self.mScene.scPopulateGraphDataStructures()

    def nwInitializeFootPrintLib(self, runFootPrintCheckerOverride: bool = None):
        """Initialize footprint library
        """
        startTime = time()
        if not self.mIncorporateFootprint:
            return


        shouldRunFootPrintChecker = runFootPrintCheckerOverride if runFootPrintCheckerOverride is not None else self.mRunFootPrintChecker
        if shouldRunFootPrintChecker:

            nodeVariableSafetyPairs = {}
            if os.path.exists(self.mVariableNodeSafetyFile):
                with open(self.mVariableNodeSafetyFile, 'r') as f:
                    data = json.load(f)

                    for key, value in data.items():
                        if "," in key:
                            keys = key.split(",")
                            for k in keys:
                                if k in self.mScene.mGraph.mNodeExistDict:
                                    nodeVariableSafetyPairs[k] = value
                        else:
                            if key in self.mScene.mGraph.mNodeExistDict:
                                nodeVariableSafetyPairs[key] = value
                self.nwPrint("Variable node safety file loaded successfully")
            else:
                self.nwPrint(f"Variable node safety file {self.mVariableNodeSafetyFile} does not exist", overridePrint=True, critical=True)

            self.nwPrint("Footprint library build started!")

            self.mFootPrintViolateChecker = mtFootPrintViolateCheck(graph=self.mScene.mGraph, params=self.mParams, nodeSafety=nodeVariableSafetyPairs)

            # Run checker
            self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
            self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
            self.nwPrint("Footprint library build and load success (s): " + str(round(time() - startTime, 2)))
        else:
            self.nwPrint("Footprint library reading started!")
            with open(self.mFootPrintLibFile, 'r') as f:
                data = json.load(f)
                convertedKeys = (ast.literal_eval(key) for key in data.keys())
                self.mFootPrintViolatedLib = frozenset(convertedKeys)

                self.nwPrint("Footprint library read and load success (s): " + str(round(time() - startTime, 2)))

        self._loadForcedFootPrintNodes()
        self._loadForcedZone()
        self._loadForcedPath()
        
    def _loadForcedFootPrintNodes(self):
        startTime = time()
        if os.path.exists(self.mForcedFootPrintFile):
            with open(self.mForcedFootPrintFile, 'r') as f:
                data = json.load(f)

                # Convert string keys to tuples
                convertedKeys = []
                for key in data.keys():
                    nodePair = key.split()
                    convertedKeys.append((nodePair[0], nodePair[1]))

                # Store them in a frozenset
                self.mForcedFootPrintNodesSet = frozenset(convertedKeys)
                self.nwPrint("Force footprint nodes load success " + str(round(time() - startTime, 2)) + "s")
        else:
                self.nwPrint(f"Force footprint nodes file {self.mForcedFootPrintFile} does not exist", overridePrint=True, critical=True)


    def _loadForcedZone(self):
        startTime = time()
        if os.path.exists(self.mForcedZoneConstraintsFile):
            with open(self.mForcedZoneConstraintsFile, mode='r') as f:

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
        else:
                self.nwPrint(f"Forced-Zones file {self.mForcedZoneConstraintsFile} does not exist", overridePrint=True, critical=True)

    def _loadForcedPath(self):
        startTime = time()
        if os.path.exists(self.mForcedPathConstraintsFile):
            with open(self.mForcedPathConstraintsFile, mode='r') as f:
                data = json.load(f)
                convertedKeys = []
                for key, value in data.items():
                    paths = key.split()
                    path1 = paths[0].split(',')
                    path2 = paths[1].split(',')

                    mode1, mode2 = value[0], value[1]

                    paths1 = self._expandPathByMode(path1, mode1)
                    paths2 = self._expandPathByMode(path2, mode2)

                    for combination in itertools.product(paths1, paths2):
                        convertedKeys.append(combination)

                self.mForcedPathsList = convertedKeys
                self.nwPrint("Forced-Paths load success " + str(round(time() - startTime, 2)) + "s")
        else:
                self.nwPrint(f"Forced-Paths file {self.mForcedPathConstraintsFile} does not exist", overridePrint=True, critical=True)

    def _expandPathByMode(self, path, mode):
        expanded = []
        length = len(path)
        if mode == 1:
            expanded.append(path)
        elif mode == 2:
            for i in range(1, length + 1):
                expanded.append(path[:i])
        elif mode == 3:
            for i in range(length):
                expanded.append(path[i:length])
        elif mode == 4:
            for k in range(1, length + 1):
                expanded.append(path[:k])
                expanded.append(path[k-1:length])
        elif mode == 5:
            for i in range(length - 1):
                expanded.append(path[i:length])
        elif mode == 6 and length > 1:
            for i in range(2, length + 1):
                expanded.append(path[:i])
        else:
            expanded.append(path)
        return expanded


    def nwSaveParams(self):
        """Save Params.
        """
        self.nwPrint("Please wait. Saving the params just for once!", "", True)
        with open('logs/'+ self.mStartTimeStamp + '/Params_' + self.mStartTimeStamp + ".pickle", 'wb') as file:
            pickle.dump(self.mParams, file) 
        self.nwPrint("Params saved!")
    
    def nwSaveMap(self):
        """Save map for replay.
        """

        log_dir = os.path.join("logs", self.mStartTimeStamp)
        os.makedirs(log_dir, exist_ok=True)
        mapName = os.path.basename(self.mMapFilePath) if self.mUseMapFile else "scene.map"
        saveMapFilePath = os.path.join(log_dir, mapName)

        self.nwPrint("Saving the map file " + mapName, "", True)
        try:
            if self.mUseMapFile:
                with open(self.mMapFilePath, encoding="utf-8") as map:
                    map_data = json.load(map)
            else:
                map_data = self.mSceneSyncer.mSceneData

            with open(saveMapFilePath, 'w', encoding="utf-8") as saveMap:
                json.dump(map_data, saveMap, indent=4)
        except Exception as e:
            self.nwPrint(f"Failed to save map: {e}")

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
        self.mRequestReplyLogger.info(json.dumps(combinedJson))
