# Copyright 2022 Addverb Technologies.
import random
import pygame
import copy
import json
import numpy as np
from time import time
from colorama import Fore
from collections import deque
from fleetFunctionalities.Fleet import ffAgent
from robotUtilities.Robot import ruRobot
class puAnimator:
    """Class animator contains plottings methods
    """
    def __init__(self, width, height, dt, delay, numAgents, counterLimits):
        self.mAnimating = True
        self.mPause = False
        self.mShowAgentId = True
        self.mShowNodeNames = False
        self.mShowZoneTable = False
        self.mWidth = width
        self.mHeight = height
        self.mTextFontSize = 16
        self.mCharHeight = self.mTextFontSize
        self.mCharWidth = self.mTextFontSize * 0.6
        self.mMouseX = 0
        self.mMouseY = 0
        self.mMinMapX = 0
        self.mMinMapY = 0
        self.mTotalDrops = 0
        self.mSimTime = 0
        self.mMinReservation, self.mNumReservation = [], []
        self.mNodesWithOnlyNormalSafety = []
        self.mNodesWithReducedSafety = []
        self.mNodesWithNoSafety = []

        self.mMaxMapX = 0
        self.mMaxMapY = 0
        
        self.mFPkeys = []
         
        self.mOffestMapX = 0
        self.mOffestMapY = self.mHeight

        self.mNumAgents = numAgents
        self.mScale = 1.0
        self.mScaleUser = 0.0
        self.mCounterMin, self.mCounterMax, self.mCounterStep = counterLimits 
        self.mCounterUser = 0
        self.mMousePressed = False
        self.mMousePose = deque(maxlen=2)

        pygame.init()
        self.mFont = pygame.font.Font('freesansbold.ttf', self.mTextFontSize)
        self.mScreen = pygame.display.set_mode((self.mWidth, self.mHeight), pygame.RESIZABLE)
        self.mClock = pygame.time.Clock()
        self.mColors = []
        for i in range(numAgents):
            self.mColors.append(self.puGenerateRandomColor())

        if dt + delay <= 0:
            raise Exception("Increase delay. delay >= -dt not accepted")
        self.mFps = 1/(dt + delay)
        self.startTime = pygame.time.get_ticks()
        
    def puToPygameUnit(self, unit):
        """Convert meters to pixels

        Args:
            unit (float): value

        Returns:
            int: pixels
        """
        unit = int(unit/(0.038/self.mScale))
        return unit
    
    def puPygameUnitToOrg(self, pixels):
        """Convert pixels to meters

        Args:
            pixels (int): value

        Returns:
            float: meters
        """
        meters = pixels * (0.038 / self.mScale)
        return meters

    def puToPygameX(self, x):
        """Convert x position to pixel considering origin and map offest

        Args:
            x (float): x position

        Returns:
            int: pixels
        """
        x = int((x - self.mMinMapX)/(0.038/self.mScale) + self.mOffestMapX)
        return x
    
    def puToPygameY(self, y):
        """Convert y position to pixel considering origin and map offest

        Args:
            y (float): y position

        Returns:
            int: pixels
        """
        y = int(self.mOffestMapY - (y - self.mMinMapY)/(0.038/self.mScale))
        return y

    def puPygameXToOrg(self, xPixel):
        """Convert x pixel position back to the original x position on the map.

        Args:
            xPixel (int): x position in pixels

        Returns:
            float: original x position
        """
        x = (xPixel - self.mOffestMapX) * (0.038 / self.mScale) + self.mMinMapX
        return x


    def puPygameYToOrg(self, yPixel):
        """Convert y pixel position back to the original y position on the map.

        Args:
            yPixel (int): y position in pixels

        Returns:
            float: original y position
        """
        y = (self.mOffestMapY - yPixel) * (0.038 / self.mScale) + self.mMinMapY
        return y


    def puGenerateRandomColor(self):
        """Random color generator

        Returns:
            list: list of colors RGB
        """
        return (random.randint(10, 255), random.randint(10, 255), random.randint(10, 255))

    def puDisplayElapsedTime(self):
        elapsedMS = pygame.time.get_ticks() - self.startTime
        hours = elapsedMS // (1000 * 60 * 60)
        minutes = (elapsedMS // (1000 * 60)) % 60
        seconds = (elapsedMS // 1000) % 60
        timeStr = "{:02d}:{:02d}:{:02d}".format(hours, minutes, seconds)
        return timeStr

    def puTextPlot(self, text, pos, color, font=0):
        """Display a text 

        Args:
            text (string): text to display
            pos (list): position 
            color (list): [text color, background color]
            font (int, optional): Font size. Defaults to 0.
        """
        if font == 0:
            font = self.mTextFontSize
        self.mFont = pygame.font.Font('freesansbold.ttf', font)
        textCore = self.mFont.render(text, True, color[0], color[1])
        textCoreRect = textCore.get_rect()
        textCoreRect.center = (self.puToPygameX(pos[0]), self.puToPygameY(pos[1]))
        self.mScreen.blit(textCore, textCoreRect)

    def puFleetInfo(self, zoneSolutionDict, mfootPrintLibVis):

        if self.mShowZoneTable:
            cellX, cellY = self.mWidth / 2 + 300, 200
            self.puTextPlot("Zone name", [self.puPygameXToOrg(cellX), self.puPygameYToOrg(cellY)], [pygame.Color("black"), pygame.Color("white")], 13)
            self.puTextPlot("Assigned agent", [self.puPygameXToOrg(cellX+100), self.puPygameYToOrg(cellY)], [pygame.Color("black"), pygame.Color("white")], 13)
            for zone, agent in zoneSolutionDict.items():
                cellY+=30
                self.puTextPlot(str(zone), [self.puPygameXToOrg(cellX), self.puPygameYToOrg(cellY)], [pygame.Color("gray37"), pygame.Color("white")], 11)
                self.puTextPlot(str(agent),[self.puPygameXToOrg(cellX+100), self.puPygameYToOrg(cellY)], [pygame.Color("gray37"), pygame.Color("white")], 11)

        if len(mfootPrintLibVis) != 0:
            if len(self.mFPkeys) == 0:
                self.mFPkeys = list(mfootPrintLibVis.keys())
            violatedPos = mfootPrintLibVis[self.mFPkeys[self.mCounterUser]]
            violatedPosPygameUnit = copy.deepcopy(violatedPos) 

            for i, pos in enumerate(violatedPos[0]):
                for j in range(len(violatedPos[2])):
                    violatedPosPygameUnit[2][j][0] = self.puToPygameX(pos[0] + violatedPos[2][j][0])
                    violatedPosPygameUnit[2][j][1] = self.puToPygameY(pos[1] + violatedPos[2][j][1])
                if i == 0 or i == len(violatedPos[0]) - 1:
                    pygame.draw.polygon(self.mScreen, pygame.Color("blue"), violatedPosPygameUnit[2], 2)

            for i, pos in enumerate(violatedPos[1]):
                for j in range(len(violatedPos[3])):
                    violatedPosPygameUnit[3][j][0] = self.puToPygameX(pos[0] + violatedPos[3][j][0])
                    violatedPosPygameUnit[3][j][1] = self.puToPygameY(pos[1] + violatedPos[3][j][1])
                if i == 0 or i == len(violatedPos[1]) - 1:
                    pygame.draw.polygon(self.mScreen, pygame.Color("red"), violatedPosPygameUnit[3], 2)   
                
    def puUI(self):
        # Convert all text positions using puPygameXToOrg and puPygameYToOrg
        textPosition = [self.puPygameXToOrg(self.mWidth / 2 - 800), self.puPygameYToOrg(20)]
        self.puTextPlot("Agents alive: " + str(self.mNumAgents), textPosition, [pygame.Color("chartreuse3"), pygame.Color("white")])

        # Animation paused/running status
        statusTextPos = [self.puPygameXToOrg(self.mWidth / 2 + 600), self.puPygameYToOrg(20)]
        if self.mPause:
            self.puTextPlot("Animation Paused", statusTextPos, [pygame.Color("white"), pygame.Color("red")])
        else:
            self.puTextPlot("Animation Running", statusTextPos, [pygame.Color("white"), pygame.Color("green")])

        # Controls info
        controlsTextPos = [self.puPygameXToOrg(900), self.puPygameYToOrg(self.mHeight - 20)]
        self.puTextPlot("Reset View: HOME_KEY | Pause: SPACEBAR | Go back/forward: LEFT_KEY/RIGHT_KEY | Increase/decrease frame step: UP_KEY/DOWN_KEY | Show Node Names: TAB_KEY | Show Zone Table: C_KEY", 
                        controlsTextPos, [pygame.Color("white"), pygame.Color("gray37")])

        # Wall time
        wallTimeTextPos = [self.puPygameXToOrg(self.mWidth / 2 - 500), self.puPygameYToOrg(20)]
        self.puTextPlot("Wall Time: " + self.puDisplayElapsedTime(), wallTimeTextPos, [pygame.Color("gray37"), pygame.Color("white")])

        # Simulation time/frame
        simTimeTextPos = [self.puPygameXToOrg(self.mWidth / 2 - 80), self.puPygameYToOrg(20)]
        self.puTextPlot("Sim Time/Frame: " + str(self.mSimTime), simTimeTextPos, [pygame.Color("deepskyblue"), pygame.Color("white")])

        # Fast forward increment
        fastForwardTextPos = [self.puPygameXToOrg(self.mWidth / 2 + 300), self.puPygameYToOrg(20)]
        self.puTextPlot("Frame step : " + str(round(self.mCounterStep, 2)), fastForwardTextPos, [pygame.Color("gray37"), pygame.Color("white")])


    def puDisplayNodeNames(self, scene):
        if self.mShowNodeNames:
            for node in scene.mGraph.mNodeObjectList:            
                self.puTextPlot(str(node.mName), [node.mX, node.mY], [pygame.Color("gray"), pygame.Color("white")], 10)

    def puMapPlot(self, scene):
        """Display entire map

        Args:
            scene (scScene): scenario being simulated
        """
        self.mMinMapX = scene.mGraph.mMinMapX - 5
        self.mMinMapY = scene.mGraph.mMinMapY - 5  
        
        self.mMaxMapX = scene.mGraph.mMaxMapX + 5
        self.mMaxMapY = scene.mGraph.mMaxMapY + 5

        self.mScale = max(0.05, self.mScaleUser + min((self.mHeight*0.038)/(self.mMaxMapY - self.mMinMapY), 
                                                      (self.mWidth*0.038)/(self.mMaxMapX - self.mMinMapX)))
        
        for node in scene.mGraph.mNodeObjectList:            
            distToCursor = np.sqrt((self.mMouseX - self.puToPygameX(node.mX))**2 + (self.mMouseY - self.puToPygameY(node.mY))**2)
            
            if distToCursor <= self.puToPygameUnit(0.2):
                nodeNamePos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4))]
                self.puTextPlot("Node name = " + node.mName, nodeNamePos, [pygame.Color("gray"), pygame.Color("white")])
                nodeTypePos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)+25)]
                self.puTextPlot("Node type = " + node.mType, nodeTypePos, [pygame.Color("gray"), pygame.Color("white")])
                nodePosPos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)+50)]
                self.puTextPlot("Node position = (" + str(round(node.mX,2)) + "m,  " + str(round(node.mY,2)) + "m)", 
                                nodePosPos, [pygame.Color("gray"), pygame.Color("white")])
                isAliasAvl = False
                if node.mAlias:
                    isAliasAvl = True
                    nodeAliasPos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)+75)]
                    self.puTextPlot("Node Alias = " + str(node.mAlias),
                                    nodeAliasPos, [pygame.Color("gray"), pygame.Color("white")])
                if node.mLinkedNodeNames:
                    if isAliasAvl:
                        linkedNodesPos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)+100)]
                    else:
                        linkedNodesPos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)+75)]
                    self.puTextPlot(f"Linked Nodes = " + " ".join(node.mLinkedNodeNames),
                                    linkedNodesPos, [pygame.Color("gray"), pygame.Color("white")])

            if scene.mPickNodeType in node.mType and all(n in node.mName for n in scene.mPickNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("green"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))                
            elif scene.mDropNodeType in node.mType and all(n in node.mName for n in scene.mDropNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("pink"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mHospitalNodeType in node.mType and all(n in node.mName for n in scene.mHospitalNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("purple"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mWaitNodeType in node.mType and all(n in node.mName for n in scene.mWaitNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("gray"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mBinNodeType in node.mType and all(n in node.mName for n in scene.mBinNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("orange"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mPredockNodeType in node.mType and all(n in node.mName for n in scene.mPredockNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("goldenrod1"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mChargeNodeType in node.mType and all(n in node.mName for n in scene.mChargeNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("blue"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mChargedockNodeType in node.mType and all(n in node.mName for n in scene.mChargedockNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("cadetblue1"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mParkNodeType in node.mType and all(n in node.mName for n in scene.mParkNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("yellow"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mPostdockNodeType in node.mType and all(n in node.mName for n in scene.mPostdockNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("orange3"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            
            pygame.draw.circle(self.mScreen, pygame.Color("black"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.05), self.puToPygameUnit(0.2))

            if self.mShowNodeNames:
                self.puTextPlot(str(node.mName), [node.mX, node.mY], [pygame.Color("gray"), pygame.Color("white")], 10)

        for edge in scene.mGraph.mEdgeObjectList:
            fromNodeX = edge.mFromNode.mX
            fromNodeY = edge.mFromNode.mY
            toNodeX = edge.mToNode.mX
            toNodeY = edge.mToNode.mY
     
            pygame.draw.line(self.mScreen, pygame.Color("gray"), (self.puToPygameX(fromNodeX), self.puToPygameY(fromNodeY)), (self.puToPygameX(toNodeX), self.puToPygameY(toNodeY)))
            self.puDrawArrow([fromNodeX, fromNodeY], [toNodeX, toNodeY])

        for key in scene.mGraph.mZoneDict:
            zone = scene.mGraph.mZoneDict[key]
            for box in zone["boxes"]:
                center = box["center"]
                length, breadth = box["length"], box["breadth"]
                self.puDrawRectangle(center, length, breadth, 0, pygame.Color("yellow"), False, 0.2)
                self.puTextPlot(key, center, [pygame.Color("gray"), pygame.Color("white")], 12)
        
    def puDrawArrow(self, fromNodePos, toNodePos, color=pygame.Color("black"), width=3):
        fromNodeX, fromNodeY = self.puToPygameX(fromNodePos[0]), self.puToPygameY(fromNodePos[1])
        toNodeX, toNodeY = self.puToPygameX(toNodePos[0]), self.puToPygameY(toNodePos[1])
    
        # Calculate midpoint of the line
        midX = (fromNodeX + toNodeX) // 2
        midY = (fromNodeY + toNodeY) // 2
        
        # Calculate the angle of the line
        angle = np.arctan2(toNodeY - fromNodeY, toNodeX - fromNodeX)
        
        # Draw an arrow at the midpoint of the line
        arrowLength = width
        arrowAngle = np.pi / 4  # Angle of the arrowhead

        # Calculate the points of the arrowhead
        x1 = midX - arrowLength * np.cos(angle - arrowAngle)
        y1 = midY - arrowLength * np.sin(angle - arrowAngle)
        x2 = midX - arrowLength * np.cos(angle + arrowAngle)
        y2 = midY - arrowLength * np.sin(angle + arrowAngle)

        # Draw the arrowhead
        pygame.draw.polygon(self.mScreen, color, [(midX, midY), (x1, y1), (x2, y2)])
    
    def puPrint(self, text, critcal = False):
        print(Fore.LIGHTYELLOW_EX + "[Animator]: \t" + text)
    
    def puCyclicNodes(self, scene, cyclicNodes):
        for i, cycle in enumerate(cyclicNodes):
            cycle = list(cycle)
            for nodeName in cycle:
                index = scene.mGraph.mNodeExistDict[nodeName]
                node = scene.mGraph.mNodeObjectList[index]
                pygame.draw.circle(self.mScreen, self.mColors[i], 
                                   (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.3), 1)
            
    def mtRotationMatrix(self, theta):
        return np.array([[np.cos(theta), -np.sin(theta)], 
                         [np.sin(theta), np.cos(theta)]])
    
    def puDrawLine(self, fromNode, toNode, color, thickness):
        pygame.draw.line(self.mScreen, color, (self.puToPygameX(fromNode.mX), self.puToPygameY(fromNode.mY)), 
                            (self.puToPygameX(toNode.mX), self.puToPygameY(toNode.mY)), self.puToPygameUnit(thickness))
        
    def puDrawRectangle(self, center, length, breadth, yaw, color, notFill, alpha = 1):
        surface = pygame.Surface((self.puToPygameUnit(length), 
                                      self.puToPygameUnit(breadth)), 
                                      pygame.SRCALPHA)
        surface.set_alpha(alpha * 255)
        pygame.draw.rect(surface, color, (0, 0, self.puToPygameUnit(length), self.puToPygameUnit(breadth)), int(notFill))
        if notFill is False:
            pygame.draw.rect(surface, pygame.Color("black"), (0, 0, self.puToPygameUnit(length), self.puToPygameUnit(breadth)), 1)
        rotatedSurface = pygame.transform.rotate(surface, np.degrees(yaw))
        rotatedRect = rotatedSurface.get_rect()
        rotatedRect.center = (self.puToPygameX(center[0]), self.puToPygameY(center[1]))
        self.mScreen.blit(rotatedSurface, rotatedRect.topleft)

    def puDrawCross(self, color, node):
        # Length of the cross arms
        crossLength = self.puToPygameUnit(1)
        
        # Coordinates for the center of the cross
        centerX = self.puToPygameX(node.mX)
        centerY = self.puToPygameY(node.mY)
        
        # Draw horizontal line of the cross
        pygame.draw.line(self.mScreen, pygame.Color(color), 
                        (centerX - crossLength*np.cos(np.pi/4), centerY - crossLength*np.sin(np.pi/4)), 
                        (centerX + crossLength*np.cos(np.pi/4), centerY + crossLength*np.sin(np.pi/4)), 2)

        # Draw vertical line of the cross
        pygame.draw.line(self.mScreen, pygame.Color(color), 
                        (centerX - crossLength*np.cos(np.pi/4), centerY + crossLength*np.sin(np.pi/4)), 
                        (centerX + crossLength*np.cos(np.pi/4), centerY - crossLength*np.sin(np.pi/4)), 2)

    def puRobotsAgentsPlot(self, robots, agents):
        """Display robot, robot's reserved path, robot's entire path

        Args:
            robots (list): robots in filed
            agents (list): agents in scenario
        """
        loopIdx = 0
        for (robot, agent) in zip(robots, agents):
            # Draw robot rectangle with orientation
            
            if agent.mPicked:
                self.puDrawRectangle([robot.mX, robot.mY], robot.mALength+robot.mFrontLoadedDimension+robot.mRearLoadedDimension,
                                     robot.mBLength+robot.mLeftLoadedDimension+robot.mRightLoadedDimension, robot.mTheta, self.mColors[robot.mId], False)
            else:
                self.puDrawRectangle([robot.mX, robot.mY], robot.mALength, robot.mBLength, robot.mTheta, self.mColors[robot.mId], False)

            # Draw reserved path
            for i in range(0, len(robot.mShortestPath)-1):
                self.puDrawLine(robot.mShortestPath[i], robot.mShortestPath[i+1], self.mColors[robot.mId], 0.2)

            if self.mMousePressed:
                pressedPose = [self.mMouseX, self.mMouseY]
                if pressedPose not in self.mMousePose:
                    self.mMousePose.append(pressedPose)

            for pose in self.mMousePose:
                distToCursor = np.sqrt((pose[0] - self.puToPygameX(robot.mX))**2 + (pose[1] - self.puToPygameY(robot.mY))**2)
                if distToCursor <= self.puToPygameUnit(0.5):

                    # Draw text for agent details
                    typePos = [self.puPygameXToOrg(int(3*self.mWidth/4)), self.puPygameYToOrg(int(self.mHeight/4)-25)]
                    self.puTextPlot("Type = " + str(robot.mType) + " Goal = " + agent.mShortestPath[-1].mName, typePos, [pygame.Color("gray"), pygame.Color("white")])

                    # Draw agent's shortest path
                    for i in range(0, len(agent.mShortestPath) - 1):
                        node = agent.mShortestPath[i]
                        nextNode = agent.mShortestPath[i+1]
                        self.puDrawLine(node, nextNode, self.mColors[agent.mId], 0.2)
                        if i == len(agent.mShortestPath) - 2:
                            self.puDrawCross(pygame.Color("red"), nextNode)

                        pygame.draw.circle(self.mScreen, pygame.Color("white"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                    self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
                        pygame.draw.circle(self.mScreen, pygame.Color("black"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                    self.puToPygameUnit(0.2), 1)
                    
                    # Draw agent's path with safety rectangle
                    for i in range(0, len(agent.mOrientationPath)):
                        node = agent.mShortestPath[i]
                        copyOrientatioNode = copy.deepcopy(agent.mOrientationPath[i])
                        if "Rotation" in copyOrientatioNode:
                            copyOrientatioNode.remove("Rotation")

                        for k in range(0, len(agent.mOrientationPath[i])):
                            if agent.mOrientationPath[i][k] != "Rotation":
                                footprintRotation = np.deg2rad(float(agent.mOrientationPath[i][k]))
                                if agent.mUseExtendedSafetyAtEnd and \
                                    (node.mName not in self.mNodesWithOnlyNormalSafety + self.mNodesWithNoSafety + self.mNodesWithReducedSafety):
                                    offsetX, offsetY = self.mtRotationMatrix(footprintRotation) @ np.array([[0.5*robot.mFrontExtendedSafety-0.5*robot.mRearExtendedSafety],
                                                                                [-0.5*robot.mLeftExtendedSafety+0.5*robot.mRightExtendedSafety]])
                                    if i == 0:
                                        self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontExtendedSafety+robot.mRearExtendedSafety,
                                            robot.mBLength+robot.mLeftExtendedSafety+robot.mRightExtendedSafety, footprintRotation, self.mColors[robot.mId], False, 0.5)
                                    else:
                                        self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontExtendedSafety+robot.mRearExtendedSafety,
                                            robot.mBLength+robot.mLeftExtendedSafety+robot.mRightExtendedSafety, footprintRotation, self.mColors[robot.mId], True)
                                elif node.mName not in self.mNodesWithNoSafety and node.mName not in self.mNodesWithReducedSafety and node.mType not in {"bin", "charge", "chargeDock"}:
                                    offsetX, offsetY = self.mtRotationMatrix(footprintRotation) @ np.array([[0.5*robot.mFrontSafety-0.5*robot.mRearSafety],
                                                                                [-0.5*robot.mLeftSafety+0.5*robot.mRightSafety]])
                                    if i == 0:
                                        self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontSafety+robot.mRearSafety,
                                            robot.mBLength+robot.mLeftSafety+robot.mRightSafety, footprintRotation, self.mColors[robot.mId], False, 0.3)
                                    else:
                                        self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontSafety+robot.mRearSafety,
                                            robot.mBLength+robot.mLeftSafety+robot.mRightSafety, footprintRotation, self.mColors[robot.mId], True)
                                elif node.mName in self.mNodesWithReducedSafety or node.mType in {"charge", "chargeDock"}:
                                    offsetX, offsetY = self.mtRotationMatrix(footprintRotation) @ np.array([[0.5*robot.mFrontReducedSafety-0.5*robot.mRearReducedSafety],
                                                                                [-0.5*robot.mLeftReducedSafety+0.5*robot.mRightReducedSafety]])
                                    if i == 0:
                                        self.puDrawRectangle([node.mX+offsetX,node.mY+offsetY], robot.mALength+robot.mFrontReducedSafety+robot.mRearReducedSafety,
                                            robot.mBLength+robot.mLeftReducedSafety+robot.mRightReducedSafety, footprintRotation, self.mColors[robot.mId], False, 0.5)
                                    else:
                                        self.puDrawRectangle([node.mX+offsetX,node.mY+offsetY], robot.mALength+robot.mFrontReducedSafety+robot.mRearReducedSafety,
                                            robot.mBLength+robot.mLeftReducedSafety+robot.mRightReducedSafety, footprintRotation, self.mColors[robot.mId], True)
                                else:
                                    if i == 0:
                                        self.puDrawRectangle([node.mX, node.mY], robot.mALength,
                                            robot.mBLength, footprintRotation, self.mColors[robot.mId], False, 0.3)
                                    else:
                                        self.puDrawRectangle([node.mX, node.mY], robot.mALength,
                                            robot.mBLength, footprintRotation, self.mColors[robot.mId], True)
                            else:
                                if robot.mRadius <= 0:
                                    radius = radius = np.sqrt(robot.mALength**2 + robot.mBLength**2)/ 2
                                else:
                                    radius = robot.mRadius
                                pygame.draw.circle(self.mScreen, self.mColors[robot.mId], (self.puToPygameX(node.mX), self.puToPygameY(node.mY)),
                                self.puToPygameUnit(radius), 1)
                            self.puTextPlot(str(copyOrientatioNode), [node.mX+0.1, node.mY], [pygame.Color("black"), pygame.Color("white")], 10)

            # Draw a circle for heading
            headX, headY = np.array([[robot.mX], [robot.mY]]) + self.mtRotationMatrix(robot.mTheta) @ np.array([[robot.mALength/2],
                                    [0]]) 
            self.puDrawArrow([robot.mX, robot.mY], [headX[0], headY[0]], pygame.Color("white"), self.puToPygameUnit(robot.mBLength)/1.8)

            if "dropping" in (agent.mBehaviourState, agent.mPreviousBehaviourState) :
                pygame.draw.circle(self.mScreen, pygame.Color("white"), (self.puToPygameX(robot.mX), self.puToPygameY(robot.mY)),
                                int(self.puToPygameUnit(robot.mBLength)/4), int(self.puToPygameUnit(robot.mBLength)/4))
                pygame.draw.circle(self.mScreen, pygame.Color("red"), (self.puToPygameX(robot.mX), self.puToPygameY(robot.mY)),
                                int(self.puToPygameUnit(robot.mBLength)/5), int(self.puToPygameUnit(robot.mBLength)/5))
            
            if agent.mBehaviourState == "subgoal":
                self.puTextPlot("HOLD", [robot.mX, robot.mY], 
                                [pygame.Color("black"), pygame.Color("white")], 8)
            
            # Draw agent id
            self.puTextPlot(str(agent.mId), [robot.mX + 0.3, robot.mY + 0.2], 
                                [pygame.Color("black"), pygame.Color("white")], 12)
            
            loopIdx+=1
            
                  
        
    def puAnimate(self, scene, robots, agents, totalDrops=-100, simTime=-100, zoneSolutionDict={}, mfootPrintLibVis=[]):
        """Main entry of displaying simulation

        Args:
            scene (mScene): scenario being simulated
            robots (list): robots in field
            agents (list): agents in scenario
        """
        self.mTotalDrops =  totalDrops
        self.mSimTime = simTime
        if self.mAnimating:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.mAnimating = False

                elif event.type == pygame.MOUSEBUTTONUP:
                    if event.button == 1:  
                        self.mMousePressed = False

                elif event.type == pygame.MOUSEBUTTONDOWN:
                    if event.button == 1:
                        self.mMouseX, self.mMouseY = pygame.mouse.get_pos()
                        self.mMousePressed = True

                    elif event.button == 4:
                        self.mScaleUser += 0.05
                        
                    elif event.button == 5:
                        self.mScaleUser -= 0.05
                        self.mScaleUser = max(0.0, self.mScaleUser)

                elif event.type == pygame.MOUSEMOTION and self.mMousePressed:
                    self.mOffestMapX += event.pos[0] - self.mMouseX
                    self.mOffestMapY += event.pos[1] - self.mMouseY
                    self.mMouseX = event.pos[0]
                    self.mMouseY = event.pos[1]

                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_SPACE:
                        self.mPause = not self.mPause
                    if event.key == pygame.K_c:
                        self.mShowZoneTable = not self.mShowZoneTable
                    if event.key == pygame.K_TAB:
                        self.mShowNodeNames = not self.mShowNodeNames
                    if event.key == pygame.K_HOME:
                        self.mOffestMapX = 0
                        self.mOffestMapY = self.mHeight
                        self.mScaleUser = 0.0
                    if event.key == pygame.K_UP:
                        self.mCounterStep += 5
                        self.mCounterStep = min(100, self.mCounterStep)
                    if event.key == pygame.K_DOWN:
                        self.mCounterStep -= 5
                        self.mCounterStep = max(1, self.mCounterStep)

            keysPressed = pygame.key.get_pressed()
            if keysPressed[pygame.K_LEFT]:
                self.mCounterUser -= self.mCounterStep
            if keysPressed[pygame.K_RIGHT]:
                self.mCounterUser += self.mCounterStep

            if len(mfootPrintLibVis) == 0:
                if not self.mPause:
                    self.mCounterUser += 1
            self.mCounterUser = max(self.mCounterMin, self.mCounterUser)
            self.mCounterUser = min(self.mCounterMax, self.mCounterUser)
            
                        
            self.mScreen.fill('white')    
            self.puMapPlot(scene)
            self.puUI()
            self.puFleetInfo(zoneSolutionDict, mfootPrintLibVis)
            if self.mNumAgents:
                self.puRobotsAgentsPlot(robots, agents)
            self.puDisplayNodeNames(scene)   
            pygame.display.flip()
            self.mClock.tick(self.mFps)
            # pygame.event.pump()
            
        if not self.mAnimating:
            pygame.quit()

    def pyAnimateGrpcLogs(self, params, scene, reservationObj):
        graph = scene.mGraph
        
        rObj = reservationObj[self.mCounterUser]
        robotsInField = []
        agentsInScenario = []
    
        request = rObj["request"]
        reply = rObj["reply"]
        zoneSolutionDict = rObj["zoneSolution"]

        listOfAgentIds = request["id"]
        listOfRobotYaw = request["currentYaw"]
        useExtendedSafetyAtEnd = [False] * len(listOfAgentIds)
        if "useExtendedSafetyAtEnd" in request:
            useExtendedSafetyAtEnd = request["useExtendedSafetyAtEnd"]

        globalShortestPath = [[graph.mNodeObjectList[graph.mNodeExistDict[name]] for name in agentPath["name"]] for agentPath in request["agentPaths"]]
        globalOrientationPathInfo = [[[str(int(value)) if value != -100 else 'Rotation' for value in nodeYaw["value"]] for nodeYaw in orientationPath["nodeYaws"]] for orientationPath in request["agentOrientations"]]
        listOfAgentTypes = request["agentType"]
        reservationIndex = reply["numReservation"] 
        minReservation = request["minReservation"]
        agentPickedStatus = request["agentPickedStatus"]
        timestamp = str(rObj["timestamp"]).replace('_', ':')
        self.mNumAgents = len(listOfAgentIds)
        
        self.mMinReservation = minReservation
        self.mNumReservation = reservationIndex

        for i in range(len(listOfAgentIds)):
            if "nodesWithOnlyNormalSafety" in params:
                self.mNodesWithOnlyNormalSafety = params["nodesWithOnlyNormalSafety"]
            if "nodesWithNoSafety" in params:
                self.mNodesWithNoSafety = params["nodesWithNoSafety"]
            if "nodesWithReducedSafety" in params:
                self.mNodesWithReducedSafety = params["nodesWithReducedSafety"]

            agent = ffAgent(listOfAgentIds[i], listOfAgentTypes[i], useExtendedSafetyAtEnd[i], [], [], agentPickedStatus[i])
            robot = ruRobot(listOfAgentIds[i], listOfAgentTypes[i], 
                            params[listOfAgentTypes[i]]["robotRadius"],
                            params[listOfAgentTypes[i]]["robotDimension"],
                            params[listOfAgentTypes[i]]["robotSafety"],
                            params[listOfAgentTypes[i]]["robotReducedSafety"],
                            params[listOfAgentTypes[i]]["robotExtendedSafety"],
                            params[listOfAgentTypes[i]]["robotLoadedDimension"])
            
            agent.mShortestPath = globalShortestPath[i]
            agent.mOrientationPath = globalOrientationPathInfo[i]
            agent.ffInitializePos(agent.mShortestPath[0])

            robot.mShortestPath = globalShortestPath[i][:reservationIndex[i]]
            robot.ruInitializePos(robot.mShortestPath[0], np.deg2rad(listOfRobotYaw[i]))

            agentsInScenario.append(agent)
            robotsInField.append(robot)
  
        self.puAnimate(scene, robotsInField, agentsInScenario, -100, timestamp, zoneSolutionDict)
        

            

    