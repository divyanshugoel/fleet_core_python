"""
Agent.py: agent definition
Author: Vivek Adajania
"""
import copy

class ffAgent:
    """Agent class contains relevant agent information and status methods
    """
    def __init__(self, id, agentType, useExtendedSafetyAtEnd, behaviourFlow=[], waitDurationList=[],  pickedStatus=False):
        self.mId = id
        self.mType = agentType
        self.mUseExtendedSafetyAtEnd = useExtendedSafetyAtEnd
        for behaviour in behaviourFlow:
            if behaviour != "cherry" and behaviour != "pick" and behaviour != "drop" and behaviour != "wait" and behaviour != "hospital":
                raise Exception("Behaviour ", behaviour, " is invalid")
        self.mBehaviourFlow = copy.deepcopy(behaviourFlow)
        self.mWaitDurationList = copy.deepcopy(waitDurationList)
        self.mWaitDuration = waitDurationList[0] if len(waitDurationList) else 0

        self.mInitializedStatus = 'uninitialized'
        self.mBehaviourState = "idle"
        self.mPreviousBehaviourState = "idle"

        self.mWaitingTimeSpent = 0       
        self.mCompetitor = -1

        self.mReplanningFailed = False
        self.mGoalReachedStatus = False
        self.mGoalReachedXWayStatus = False
        self.mOptimizationInFeasible = True 
    
        self.mStartNode = []
        self.mGoalNode = []
        self.mPreviousGoalNode = []
        self.mShortestPath = []
        self.mOrientationPath = []
        self.mGlobalPath = []
        self.mGlobalOrientationPath = []
        self.mBlockNodeName = []

        self.mPicked = pickedStatus
        
    def ffInitializePos(self, startNode):
        """Initialize starting position

        Args:
            startNode (mtNode): starting node
        """
        self.mStartNode = startNode
        self.mGoalReachedXWayStatus = False
        self.mAgentHasLeftNode = False
        self.mInitializedStatus = 'Initialized'

    def ffIsGoalReached(self):
        """Check if agent reached goal

        Returns:
            bool: True or False
        """
        if self.mStartNode.mX == self.mGoalNode.mX and self.mStartNode.mY == self.mGoalNode.mY :
            return True
        return False