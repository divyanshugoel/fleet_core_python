# Copyright 2022 Addverb Technologies.
import numpy as np

class ruRobot:
    """Robot class contains relevant robot information, move and status methods 
    """
    def __init__(self, id, robotType, radius, dimension, safety, reducedSafety, extendedSafety, loadedDimension, maxLinVel=0, maxAngVel=0, goalTolerance=[0,0], dt=0, percentDistance=0):
        self.mId = id
        self.mType = robotType
        self.mRadius = radius
        [self.mALength, self.mBLength] = dimension
        [self.mFrontSafety, self.mRearSafety, self.mLeftSafety, self.mRightSafety] = safety
        [self.mFrontExtendedSafety, self.mRearExtendedSafety, self.mLeftExtendedSafety, self.mRightExtendedSafety] = extendedSafety
        [self.mFrontReducedSafety, self.mRearReducedSafety, self.mLeftReducedSafety, self.mRightReducedSafety] = reducedSafety
        [self.mFrontLoadedDimension, self.mRearLoadedDimension, self.mLeftLoadedDimension, self.mRightLoadedDimension] = loadedDimension
        self.mMaxLinVel = maxLinVel
        self.mMaxOmega = maxAngVel
        self.mGoalTolerance = goalTolerance[0]
        self.mThetaTolerance = goalTolerance[1] * np.pi/180.0
        self.mDt = dt
        self.mXWayPercentDistance = percentDistance
        
        self.mX = 0.0
        self.mY = 0.0
        self.mTheta = 0.0
        self.mLinVel = maxLinVel
        self.mOmega = maxAngVel
        self.mGoalTheta = 0.0
        self.mGoalIndex = 0
        self.mTravelledDist = 0
        self.mTotalDist = 0
        self.mLeftDist = 0
        
        self.mCollided = False
        self.mRobotHasLeftNode = False
        self.mGoalReachedStatus = True
        self.mGoalThetaReachedStatus = True
        self.mGoalReachedXWayStatus = False
        self.mOverrideGoalThetaFlag = False
        self.mStartNode = None
        self.mGoalNode = None

        self.mShortestPath = []

    def ruComputeDistances(self):
        """Compute travelled distance, total distance to travel, and left over distance
        """
        self.mTravelledDist = np.sqrt((self.mX - self.mStartNode.mX)**2 
                                      + (self.mY - self.mStartNode.mY)**2)
        self.mTotalDist = np.sqrt((self.mStartNode.mX - self.mGoalNode.mX)**2 + 
                                  (self.mStartNode.mY - self.mGoalNode.mY)**2)
        self.mLeftDist = self.mTotalDist - self.mTravelledDist

    def ruCheckRobotReached(self):
        """Update status flags based on robot's progress to goal
        """
        self.ruComputeDistances()

        # Robot reached goal?
        if self.mLeftDist <= self.mGoalTolerance:
            self.mGoalReachedStatus = True
            self.mX = self.mGoalNode.mX
            self.mY = self.mGoalNode.mY
        else:
            self.mGoalReachedStatus = False

        # Robot made x% progress?
        if self.mTravelledDist >= self.mTotalDist * self.mXWayPercentDistance/100.0 \
                                - self.mGoalTolerance:
            self.mGoalReachedXWayStatus = True
        else:
            self.mGoalReachedXWayStatus = False
        
        # Robot left node?
        if self.mTravelledDist > 0:
            self.mRobotHasLeftNode = True
        else:
            self.mRobotHasLeftNode = False

        # Robot reached desired orientation?
        # Normalize the difference between angles to handle wrapping
        angleDiff = (self.mGoalTheta - self.mTheta + np.pi) % (2 * np.pi) - np.pi

        # Check if the difference is within the tolerance
        if np.fabs(angleDiff) < self.mThetaTolerance:
            self.mGoalThetaReachedStatus = True
            self.mTheta = self.mGoalTheta
        else:
            self.mGoalThetaReachedStatus = False

        if self.mGoalThetaReachedStatus and self.mGoalReachedStatus:
            self.mStartNode = self.mGoalNode

    def ruInitializeGoal(self, goalNode, overrideGoalTheta = None):
        """Initialize robot goal node and reset status flags

        Args:
            goalNode (mtNode): goal node
        """
        self.mGoalNode = goalNode
        
        # Compute desired orientation
        if not self.ruIsStartGoalSame():
            self.mGoalTheta = np.arctan2(self.mGoalNode.mY - self.mStartNode.mY, 
                                         self.mGoalNode.mX - self.mStartNode.mX)
        else:
            if overrideGoalTheta == None:
                self.mGoalTheta = self.mTheta
                self.mOverrideGoalThetaFlag = False
            else:
                self.mGoalTheta = overrideGoalTheta
                self.mGoalThetaReachedStatus = False
                self.mOverrideGoalThetaFlag = True

        self.ruCheckRobotReached()

    def ruInitializePos(self, startNode, theta = 0):
        """Initialize robot path, start node and goal node

        Args:
            startNode (mtNode): starting node
        """
        self.mStartNode = startNode
        self.mGoalNode = startNode
        self.mX = startNode.mX
        self.mY = startNode.mY
        self.mTheta = theta

    def ruWrapToPi(self, angle):
        """Wrap angle [-pi, pi]

        Args:
            angle (float): angle in radians

        Returns:
            angle: wrapped angle in radians
        """
        if angle > np.pi:
            angle = angle - 2*np.pi
        elif angle < -np.pi:
            angle = angle + 2*np.pi
        return angle        
    
    def ruIsStartGoalSame(self):
        """Check if start node and goal node are same

        Returns:
            bool: True or False
        """
        if self.mStartNode.mX == self.mGoalNode.mX and self.mStartNode.mY == self.mGoalNode.mY :
            return True
        return False
    
    def ruMove(self):
        """Move robots using unicycle model
        """

        # Update progress status
        self.ruCheckRobotReached()

        # We first achieve desired orientation and then desired position goal
        if not self.mGoalThetaReachedStatus:
            if np.fabs(self.mGoalTheta) == np.pi:
                self.mGoalTheta = np.sign(self.mTheta if self.mTheta != 0 else 1) * np.pi

            # if np.fabs(self.mTheta) == np.pi:
            #     self.mTheta = np.sign(self.mGoalTheta if self.mGoalTheta != 0 else 1) * np.pi

            if np.fabs(self.mGoalTheta - self.mTheta) >= np.pi:
                omegaDir = -np.sign(self.mGoalTheta - self.mTheta)
            else:
                omegaDir = np.sign(self.mGoalTheta - self.mTheta)

            self.mTheta += self.mOmega * omegaDir * self.mDt
            self.mTheta = self.ruWrapToPi(self.mTheta)
        else:
            if not self.mGoalReachedStatus:
                self.mX += self.mLinVel * np.cos(self.mTheta) * self.mDt
                self.mY += self.mLinVel * np.sin(self.mTheta) * self.mDt
        
        
            
        



























