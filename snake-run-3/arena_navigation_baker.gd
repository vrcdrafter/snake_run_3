extends NavigationRegion3D
## Builds the arena navigation mesh from the tagged floor and obstacle CSG nodes.


func _ready() -> void:
	if navigation_mesh == null:
		push_error("ArenaNavigationBaker: assign a NavigationMesh before baking")
		return
	bake_navigation_mesh(true)
