@tool
@icon("res://addons/road-generator/resources/road_point.png")
class_name RoadGraphNode
extends Node3D
## Abstract base class for defining road points.
##
## @abstract
##
## Abstract base class for defining road points, existing mostly
## for typing reasons. As such, logic should remain to the strict minimum.


## Managing container (direct parent). Null until ready - setters use that to
## skip updates during scene load
var container: RoadContainer:
	get:
		if not is_node_ready():
			return null
		return get_parent() as RoadContainer
