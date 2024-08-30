# Copyright 2022 Addverb Technologies.
from collections import defaultdict 
import networkx as nx
import matplotlib.pyplot as plt

class mtCyclicDeadlockDetector:
    def __init__(self, shortestPaths, edgeExistDict, maxPathLength=3):
        self.mShortestPaths = shortestPaths
        self.mMaxPathLength = maxPathLength
        self.mEdgeExistDict = edgeExistDict
        self.mGraphDict = defaultdict(set)
        self.mVisitedDict = {}
        self.mCyclicNodeList = []
        self.mCycleDetected = False
        self.mUniqueNodes = set()
        self.mCycles = []

    def mtBuildGraph(self):
        for path in self.mShortestPaths:
            for nodeIndex in range(min(len(path), self.mMaxPathLength)):
                self.mGraphDict[path[nodeIndex]] = set()
                self.mUniqueNodes.add(path[nodeIndex])

        for path in self.mShortestPaths:
            for nodeIndex in range(min(len(path)-1, self.mMaxPathLength-1)):
                self.mGraphDict[path[nodeIndex]].add(path[nodeIndex+1]) 

        for i in range(len(self.mShortestPaths)):
            for j in range(i+1, len(self.mShortestPaths)):
                if (self.mShortestPaths[i][0], self.mShortestPaths[j][0]) in self.mEdgeExistDict:
                    self.mGraphDict[self.mShortestPaths[i][0]].add(self.mShortestPaths[j][0])
                if (self.mShortestPaths[j][0], self.mShortestPaths[i][0]) in self.mEdgeExistDict:
                    self.mGraphDict[self.mShortestPaths[j][0]].add(self.mShortestPaths[i][0])


    def mtDFS(self, root):
        self.mVisitedDict[root] = True
        self.mCyclicNodeList.append(root)

        for child in self.mGraphDict[root]:
            if child is self.mCyclicNodeList[0]:
                
                start_idx = self.mCyclicNodeList.index(child)
                cycle = set(self.mCyclicNodeList[start_idx:])
                
                if cycle not in self.mCycles:
                    if len(cycle) == 4:
                        self.mCycles.append(cycle)
                        self.mCycleDetected = True

            elif not child in self.mVisitedDict:
                if self.mtDFS(child):
                    return True

        self.mCyclicNodeList.pop()  
        return False


    def mtDetectCycle(self):
        self.mtBuildGraph()
        for node in self.mUniqueNodes:
            self.mVisitedDict.clear()
            self.mCyclicNodeList.clear()
            self.mCycleDetected = False
            self.mtDFS(node)

        return self.mCycles

    def mtVisualizeGraph(self):
        G = nx.DiGraph()
        for path in self.mShortestPaths:
            for i in range(len(path) - 1):
                G.add_edge(path[i], path[i+1])

        pos = nx.nx_pydot.graphviz_layout(G, prog="dot", root=min(self.mUniqueNodes))
        nx.draw(G, pos, with_labels=True, node_color='skyblue', node_size=1500, font_size=12, font_weight='bold')
        plt.show()