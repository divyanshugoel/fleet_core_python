# Copyright 2022 Addverb Technologies.

class mtGraph:
    """Graph definition
    """
    def __init__(self, nodeData, edgeData, zoneData = {}, zoneOffset = [0,0]):
        self.mMinMapX, self.mMaxMapX = [0, 0]
        self.mMinMapY, self.mMaxMapY = [0, 0]
        self.mZoneOffsetX, self.mZoneOffsetY = zoneOffset
        self.mNodeData = nodeData
        self.mEdgeData = edgeData
        self.mZoneData = zoneData

        self.mNodeObjectList = []
        self.mEdgeObjectList = []
        
        self.mDistNodesDict = {}
        self.mEdgeCostDict = {}
        self.mEdgeExistDict = {}
        self.mNodeExistDict = {}
        self.mNodeAdjacencyDict = {}
        self.mEdgeAdjacencyDict = {}

        self.mZoneDict = {}

        self.mNodeQuadTree = None
    
    from .nodeGraphLib.BuildGraph import mtPopulateNodeAndEdges, mPopulateEdgeAdjacencyDictionary, mPopulateNodeAdjacencyDictionary, mtPopulateZoneDicitonary
    from .nodeGraphLib.Search import mtGetOutOfPath 



