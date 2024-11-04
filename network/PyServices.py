# Copyright 2024 Addverb Technologies.
import logging.handlers
import os
import sys
import ast
import json
import logging
import datetime
import pickle
cr = os.getcwd() + "/network"
sys.path.append(cr)
sys.dont_write_bytecode = True
from typing import Optional, List
from .communication import pycr_pb2_grpc
from .communication import pyta_pb2_grpc
from scenarioCreation.Scenario import scScenario
from mathTools.ConflictResolver import mtConflictResolver 
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from colorama import Fore
from google.protobuf.json_format import MessageToJson
from time import time

class nwPyServicer(pycr_pb2_grpc.pyConflictResolverServicer, pyta_pb2_grpc.pyTaskAllocatorServicer):
    def __init__(self, params):
        self.mParams = params
        self.mVerbose = self.mParams["verbose"]
        self.mMapFilePath = self.mParams["mapFilePath"]
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mFootPrintLibFile = self.mParams["footPrintLibName"]
        self.mForceFootPrintFile = self.mParams["forceFootPrintFileName"]
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"] 
        self.mUseAgentPresentDictInTA = self.mParams["useAgentPresentDictInTA"]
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
        self.mGlobalOrientationPathInfo = []
        self.mUseExtendedSafetyAtEnd = []
        
        self.mListOfRobotYaw = []
        self.mReservedPathIndices = []
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mForceFootPrintNodesSet = {}
        self.mDeadlockPairs = {}
        self.mReassignedGoalDict = {}
        self.mFootPrintViolatedLib = {}
        self.mFootPrintViolatedLibNew = {}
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
    from .AllocateTasks import allocateTasks    
    from .GoalReassignment import reassignGoal
    
    def nwPrint(self, text, timeStamp="", overridePrint = False, critical = False):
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
            if not critical:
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
        self.mGlobalOrientationPathInfo = []
        self.mDeadlockPairs = {}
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
                self.nwPrint("Footprint library build and load success 1(s): " + str(round(time() - startTime, 2)))
            else:
                self.nwPrint("Footprint library reading started!")
                with open(self.mFootPrintLibFile + ".json", 'r') as f:
                    data = json.load(f)
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())
                    convertedKeysNew = set()
                    for key in data.keys():
                        self.nwPrint("Entry in json" + key)
                        data_tuple = ast.literal_eval(key)
                        new_tuple = tuple(item for index, item in enumerate(data_tuple) if index not in {2, 3, 6, 7})
                        convertedKeysNew.add(new_tuple)
                    self.mFootPrintViolatedLib = frozenset(convertedKeys)
                    self.mFootPrintViolatedLibNew = frozenset(convertedKeysNew)
                    print(self.mFootPrintViolatedLibNew)
                    self.nwPrint("Footprint library read and load success 2(s): "+ str(round(time() - startTime, 2)))
            
            startTime = time()
            if os.path.exists(self.mForceFootPrintFile + ".json"):
                with open(self.mForceFootPrintFile + ".json", 'r') as f:
                    data = json.load(f)

                    # Convert string keys to tuples
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())

                    # Store them in a frozenset
                    self.mForceFootPrintNodesSet = frozenset(convertedKeys)
                    self.nwPrint("Force footprint nodes load success" + str(round(time() - startTime, 2)) + "s")

    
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
        requestJson = MessageToJson(request, including_default_value_fields=True)
        replyJson = MessageToJson(reply, including_default_value_fields=True)
        combinedJson = {
            'request': json.loads(requestJson),     # Convert JSON string to dictionary
            'reply': json.loads(replyJson),         # Convert JSON string to dictionary
            'timestamp': self.mRequestTimeStamp,
            'zoneSolution': self.mZoneSolutionDict
        }
        self.mRequestReplyLogger.info(json.dumps(combinedJson))

