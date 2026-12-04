@tool
@icon("res://addons/road-generator/resources/road_intersection.png")
class_name IntersectionPriority
extends IntersectionNGon
## Junction where a through road keeps right of way, like a T-junction. The two edges with
## [member RoadPoint.traffic_control] NONE form the through road, with dashed lines between
## its lanes. Side roads end at a stop line, and corners curve with shoulders like road segments.
##
## Falls back to the NGon mesh without exactly two such edges.


const RoadSegment = preload("res://addons/road-generator/nodes/road_segment.gd")

## Texture column width in UV units
const UV_COLUMN := 0.125
## Column span with a dashed line at its end, starting in to skip the dash before it
const UV_DASHED := Vector2(0.26, 0.375)
## Column span of plain asphalt
const UV_PLAIN := Vector2(0.88, 0.995)
const MAX_STRIP_LOOPS := 64
const MAX_CORNER_LOOPS := 32
## Prevents Z-fighting, matching segment undersides
const MIN_THICKNESS := 0.001


## Edge RoadPoint in intersection space, as seen driving into the junction
class Arm:
	var rp: RoadPoint
	var facing: int
	var origin: Vector3
	var inward: Vector3
	var up: Vector3
	var right: Vector3
	## Lane edges along right, ascending
	var bounds := PackedFloat32Array()
	## RoadPoint lane index of each lane between bounds
	var lane_ids := PackedInt32Array()
	## Left and right shoulder widths
	var shoulder: Vector2
	var gutter: Vector2
	## Distance in from the RoadPoint to where the arm opens into the junction
	var mouth := 0.0

	func point(offset: float, along: float) -> Vector3:
		return origin + right * offset + inward * along

	## Side facing target, -1 for left or 1 for right
	func side_toward(target: Vector3) -> int:
		return 1 if (target - origin).dot(right) > 0.0 else -1

	func edge_offset(side: int) -> float:
		return bounds[bounds.size() - 1] if side > 0 else bounds[0]

	func shoulder_width(side: int) -> float:
		return shoulder.y if side > 0 else shoulder.x


## Through road and the side road chains either side of it
class Layout:
	var arms: Array[Arm] = []
	var first: int
	var last: int
	## Edge indices from one through edge round to the other, in edge order
	var chains: Array[PackedInt32Array] = []
	## Through road side of each chain, -1 left or 1 right looking in from the first through edge
	var sides := PackedInt32Array()


## Center line samples to offset rails from
class Spine:
	var pos := PackedVector3Array()
	var right := PackedVector3Array()
	var up := PackedVector3Array()
	## Distance along, for texture V
	var dist := PackedFloat32Array()

	func add(point: Vector3, right_dir: Vector3, up_dir: Vector3) -> void:
		var travelled := 0.0
		if not pos.is_empty():
			travelled = dist[dist.size() - 1] + point.distance_to(pos[pos.size() - 1])
		dist.append(travelled)
		pos.append(point)
		right.append(right_dir)
		up.append(up_dir)

	## Rail at offsets along right, dropped along up
	func rail(offsets: PackedFloat32Array, u: float, v_scale: float, drop := PackedFloat32Array()) -> Rail:
		var result := Rail.new()
		for i in range(pos.size()):
			var point := pos[i] + right[i] * offsets[i]
			if not drop.is_empty():
				point += up[i] * drop[i]
			result.pts.append(point)
			result.uvs.append(Vector2(u, dist[i] * v_scale))
			result.normals.append(up[i])
			result.ups.append(up[i])
		return result


## Line of mesh points, with bands built between pairs
class Rail:
	var pts := PackedVector3Array()
	var uvs := PackedVector2Array()
	var normals := PackedVector3Array()
	## Road up, to drop the underside along
	var ups := PackedVector3Array()


## Mesh surface of triangles facing along their normals
class Builder:
	var st := SurfaceTool.new()
	## Triangle corners and road ups, to drop for the underside
	var corners := PackedVector3Array()
	var ups := PackedVector3Array()
	## Gutter lips with outward normals, for the underside rim
	var rims: Array[Rail] = []

	func _init() -> void:
		st.begin(Mesh.PRIMITIVE_TRIANGLES)

	func tri(pts: Array, uvs: Array, normals: Array, road_ups: Array) -> void:
		var facing: Vector3 = normals[0] + normals[1] + normals[2]
		var order := [0, 1, 2]
		# Front faces wind clockwise, so their cross product points away from the normal
		if (pts[1] - pts[0]).cross(pts[2] - pts[0]).dot(facing) > 0.0:
			order = [0, 2, 1]
		for i in order:
			st.set_normal(normals[i])
			st.set_uv(uvs[i])
			st.add_vertex(pts[i])
			corners.append(pts[i])
			ups.append(road_ups[i])

	## Quads between two rails
	func band(a: Rail, b: Rail) -> void:
		for i in range(a.pts.size() - 1):
			var j := i + 1
			tri([a.pts[i], b.pts[i], b.pts[j]], [a.uvs[i], b.uvs[i], b.uvs[j]],
					[a.normals[i], b.normals[i], b.normals[j]], [a.ups[i], b.ups[i], b.ups[j]])
			tri([a.pts[i], b.pts[j], a.pts[j]], [a.uvs[i], b.uvs[j], a.uvs[j]],
					[a.normals[i], b.normals[j], a.normals[j]], [a.ups[i], b.ups[j], a.ups[j]])


# ------------------------------------------------------------------------------
#region Abstract overrides
# ------------------------------------------------------------------------------

func generate_mesh(intersection: Node3D, edges: Array[RoadPoint], container: RoadContainer) -> Mesh:
	if not can_generate_mesh(intersection.transform, edges):
		push_error("Conditions for priority junction mesh generation not met. Returning an empty mesh.")
		return Mesh.new()
	var layout := build_layout(intersection, edges)
	if not layout:
		return super(intersection, edges, container)

	var density := container.effective_density()
	var top := Builder.new()
	var strip := strip_spine(layout, density)
	add_strip(top, layout, strip)
	for c in range(layout.chains.size()):
		if layout.chains[c].size() > 2:
			add_side(top, layout, c, strip, density)

	top.st.index()
	var material := container.effective_surface_material()
	if material:
		top.st.set_material(material)
	var mesh: ArrayMesh = top.st.commit()

	# Underside only when every edge has a thickness, like the NGon mesh
	var thickness := INF
	for arm in layout.arms:
		thickness = minf(thickness, arm.rp.get_thickness())
	if thickness < 0.0:
		return mesh
	var under := build_underside(top, maxf(thickness, MIN_THICKNESS))
	under.st.index()
	var underside_material := container.effective_underside_material()
	if underside_material:
		under.st.set_material(underside_material)
	under.st.commit(mesh)
	return mesh


func get_warnings(intersection: Node3D, edges: Array[RoadPoint]) -> PackedStringArray:
	var warnings: PackedStringArray = super(intersection, edges)
	var through := edges.filter(func(edge): return edge.traffic_control == RoadPoint.TrafficControl.NONE)
	if through.size() != 2:
		warnings.append("Needs exactly two branches with traffic_control NONE for the through road")
	elif through[0].traffic_dir.size() != through[1].traffic_dir.size():
		warnings.append("Through road branches %s and %s need the same lane count" % [
				through[0].name, through[1].name])
	return warnings


## Room for a crossing road as wide as this one plus corner shoulders, and the stop row on side
## roads
func get_min_distance_from_intersection_point(rp: RoadPoint) -> float:
	var reach := rp.traffic_dir.size() * rp.lane_width / 2.0 \
			+ maxf(rp.shoulder_width_l, rp.shoulder_width_r) + rp.gutter_profile.x
	if rp.traffic_control != RoadPoint.TrafficControl.NONE:
		reach += STOP_ROW_SIZE * rp.lane_width / RoadPoint.DEFAULT_LANE_WIDTH
	return reach


## Builds each edge curve from the edge to the previous edge along the junction outline, like
## the NGon edge curves
func generate_edge_curves(intersection: Node3D, edges: Array[RoadPoint], container: RoadContainer) -> void:
	var layout := build_layout(intersection, edges)
	if not layout:
		super(intersection, edges, container)
		return

	var density := container.effective_density()
	var strip := strip_spine(layout, density)
	var active: Array[Path3D] = []
	var count := edges.size()
	for i in range(count):
		var path := _get_or_create_edge_curve(intersection, EDGE_PREFIX + edges[i].name)
		active.append(path)
		var outline := outer_line(layout, strip, (i - 1 + count) % count, i, density)
		outline.reverse()
		var to_path := path.transform.affine_inverse()
		var curve := Curve3D.new()
		for point in outline:
			curve.add_point(to_path * point)
		path.curve = curve
	_clear_generated_edge_curves(intersection, active)


# ------------------------------------------------------------------------------
#endregion
#region Layout
# ------------------------------------------------------------------------------

## Through road and side road chains, or null without a through road to build around
func build_layout(intersection: Node3D, edges: Array[RoadPoint]) -> Layout:
	var through := PackedInt32Array()
	for i in range(edges.size()):
		if edges[i].traffic_control == RoadPoint.TrafficControl.NONE:
			through.append(i)
	var layout := Layout.new()
	layout.arms = build_arms(intersection, edges)
	# Reported by get_warnings
	if through.size() != 2 or layout.arms.is_empty():
		return null
	layout.first = through[0]
	layout.last = through[1]
	if layout.arms[layout.first].bounds.size() != layout.arms[layout.last].bounds.size():
		return null

	var count := edges.size()
	for ends in [[layout.first, layout.last], [layout.last, layout.first]]:
		var chain := PackedInt32Array([ends[0]])
		var i: int = (ends[0] + 1) % count
		while i != ends[1]:
			chain.append(i)
			i = (i + 1) % count
		chain.append(ends[1])
		layout.chains.append(chain)

	# Sides from side road positions, else opposite the other chain. Clockwise edge order puts
	# the first chain on the left of the first through edge
	var start := layout.arms[layout.first]
	var found := PackedInt32Array([0, 0])
	for c in range(2):
		if layout.chains[c].size() > 2:
			found[c] = start.side_toward(layout.arms[layout.chains[c][1]].origin)
	if found[0] != 0 and found[0] == found[1]:
		push_warning("Side roads of %s cross the through road - using the NGon mesh" % intersection.name)
		return null
	if found[0] != 0:
		layout.sides = PackedInt32Array([found[0], -found[0]])
	elif found[1] != 0:
		layout.sides = PackedInt32Array([-found[1], found[1]])
	else:
		layout.sides = PackedInt32Array([-1, 1])
	return layout


## Arms in edge order, or empty when an edge isn't connected to the intersection
func build_arms(intersection: Node3D, edges: Array[RoadPoint]) -> Array[Arm]:
	var arms: Array[Arm] = []
	var to_local: Transform3D = intersection.transform.affine_inverse()
	for edge in edges:
		var facing := _get_edge_facing(edge, intersection)
		if facing == _IntersectNGonFacing.OTHER:
			return []

		var arm := Arm.new()
		var edge_transform: Transform3D = to_local * edge.transform
		var basis := edge_transform.basis.orthonormalized()
		var away := facing == _IntersectNGonFacing.AWAY
		arm.rp = edge
		arm.facing = facing
		arm.origin = edge_transform.origin
		arm.up = basis.y
		arm.inward = basis.z if away else -basis.z
		arm.right = arm.inward.cross(arm.up)

		# Lane edges along the RoadPoint x axis like RoadSegment - x runs left looking in when
		# facing away
		var count := edge.traffic_dir.size()
		var first := -count / 2.0 * edge.lane_width
		if edge.alignment == RoadPoint.Alignment.DIVIDER:
			first = -edge.get_rev_lane_count() * edge.lane_width
		var x_sign := -1.0 if away else 1.0
		for i in range(count + 1):
			arm.bounds.append(x_sign * (first + i * edge.lane_width))
		for i in range(count):
			arm.lane_ids.append(i)
		if away:
			arm.bounds.reverse()
			arm.lane_ids.reverse()
			arm.shoulder = Vector2(edge.shoulder_width_r, edge.shoulder_width_l)
		else:
			arm.shoulder = Vector2(edge.shoulder_width_l, edge.shoulder_width_r)
		arm.gutter = edge.gutter_profile
		if edge.traffic_control != RoadPoint.TrafficControl.NONE:
			arm.mouth = STOP_ROW_SIZE * edge.lane_width / RoadPoint.DEFAULT_LANE_WIDTH
		arms.append(arm)
	return arms


## Through road center from the first to the last through edge, right as seen from the first
func strip_spine(layout: Layout, density: float) -> Spine:
	var a := layout.arms[layout.first]
	var b := layout.arms[layout.last]
	var start := a.origin
	var end := b.origin
	var control_1 := start + a.inward * SegGeo.arc_handle_mag(a.inward, end - start)
	var control_2 := end + b.inward * SegGeo.arc_handle_mag(b.inward, start - end)
	var length := start.distance_to(end)
	var loops := clampi(ceili(length / density), 2, MAX_STRIP_LOOPS)

	var spine := Spine.new()
	for i in range(loops + 1):
		var t := float(i) / loops
		var up := a.up.lerp(b.up, t).normalized()
		var right := start.bezier_derivative(control_1, control_2, end, t).cross(up).normalized()
		# Exact ends, to meet the road segments
		if i == 0:
			right = a.right
		elif i == loops:
			right = -b.right
		spine.add(start.bezier_interpolate(control_1, control_2, end, t), right, up)
	return spine


## Curved road edge from one arm mouth to the next, right pointing out of the junction
func corner_spine(p: Arm, q: Arm, density: float) -> Spine:
	var p_side := p.side_toward(q.origin)
	var q_side := q.side_toward(p.origin)
	var start := p.point(p.edge_offset(p_side), p.mouth)
	var end := q.point(q.edge_offset(q_side), q.mouth)
	var control_1 := start + p.inward * SegGeo.arc_handle_mag(p.inward, end - start)
	var control_2 := end + q.inward * SegGeo.arc_handle_mag(q.inward, start - end)
	var length := start.distance_to(control_1) + control_1.distance_to(control_2) + control_2.distance_to(end)
	var loops := clampi(ceili(length / density), 4, MAX_CORNER_LOOPS)

	var spine := Spine.new()
	for i in range(loops + 1):
		var t := float(i) / loops
		var up := p.up.lerp(q.up, t).normalized()
		var out := start.bezier_derivative(control_1, control_2, end, t).cross(up).normalized() * p_side
		# Exact ends, to meet the shoulders either side
		if i == 0:
			out = p.right * p_side
		elif i == loops:
			out = q.right * q_side
		spine.add(start.bezier_interpolate(control_1, control_2, end, t), out, up)
	return spine


## Offsets of a through road lane edge at each strip sample, by bound index from the left
func strip_offsets(layout: Layout, bound: int, count: int) -> PackedFloat32Array:
	var a := layout.arms[layout.first]
	var b := layout.arms[layout.last]
	var last_bound := a.bounds.size() - 1
	var offsets := PackedFloat32Array()
	for i in range(count):
		var t := float(i) / (count - 1)
		# Looking from the first edge, the last edge sees the road mirrored
		offsets.append(lerpf(a.bounds[bound], -b.bounds[last_bound - bound], t))
	return offsets


## Shoulder widths and gutters at each strip sample on one side
func strip_shoulders(layout: Layout, side: int, count: int) -> Array:
	var a := layout.arms[layout.first]
	var b := layout.arms[layout.last]
	var widths := PackedFloat32Array()
	var gutters := PackedVector2Array()
	for i in range(count):
		var t := float(i) / (count - 1)
		widths.append(lerpf(a.shoulder_width(side), b.shoulder_width(-side), t))
		gutters.append(a.gutter.lerp(b.gutter, t))
	return [widths, gutters]


## Shoulder widths and gutters at each corner sample
func corner_shoulders(p: Arm, q: Arm, count: int) -> Array:
	var p_width := p.shoulder_width(p.side_toward(q.origin))
	var q_width := q.shoulder_width(q.side_toward(p.origin))
	var widths := PackedFloat32Array()
	var gutters := PackedVector2Array()
	for i in range(count):
		var t := float(i) / (count - 1)
		widths.append(lerpf(p_width, q_width, t))
		gutters.append(p.gutter.lerp(q.gutter, t))
	return [widths, gutters]


## Junction outline beside the road edges from one edge to the next, held on the road plane
## like the RoadSegment edge curves
func outer_line(layout: Layout, strip: Spine, from: int, to: int, density: float) -> PackedVector3Array:
	var line := PackedVector3Array()
	for c in range(layout.chains.size()):
		var chain := layout.chains[c]
		for k in range(chain.size() - 1):
			if chain[k] != from or chain[k + 1] != to:
				continue

			if chain.size() == 2:
				var side := layout.sides[c]
				var count := strip.pos.size()
				var lanes := layout.arms[layout.first].lane_ids.size()
				var edge := strip_offsets(layout, lanes if side > 0 else 0, count)
				var shoulders := strip_shoulders(layout, side, count)
				for i in range(count):
					var reach: float = shoulders[0][i] + shoulders[1][i].x
					line.append(strip.pos[i] + strip.right[i] * (edge[i] + side * reach))
				# The second chain runs from the last through edge back to the first
				if c == 1:
					line.reverse()
				return line

			var p := layout.arms[from]
			var q := layout.arms[to]
			var corner := corner_spine(p, q, density)
			var shoulders := corner_shoulders(p, q, corner.pos.size())
			var p_side := p.side_toward(q.origin)
			var q_side := q.side_toward(p.origin)
			if p.mouth > 0.0:
				var reach := p.shoulder_width(p_side) + p.gutter.x
				line.append(p.point(p.edge_offset(p_side) + p_side * reach, 0.0))
			for i in range(corner.pos.size()):
				line.append(corner.pos[i] + corner.right[i] * (shoulders[0][i] + shoulders[1][i].x))
			if q.mouth > 0.0:
				var reach := q.shoulder_width(q_side) + q.gutter.x
				line.append(q.point(q.edge_offset(q_side) + q_side * reach, 0.0))
			return line
	push_warning("No junction outline between edges %d and %d" % [from, to])
	return line


# ------------------------------------------------------------------------------
#endregion
#region Mesh parts
# ------------------------------------------------------------------------------

## Through road lanes, with shoulders on sides without side roads
func add_strip(top: Builder, layout: Layout, strip: Spine) -> void:
	var a := layout.arms[layout.first]
	var count := strip.pos.size()
	var v_scale := 1.0 / (4.0 * a.rp.lane_width)
	var lanes := a.lane_ids.size()
	for k in range(lanes):
		# Each lane dashes its right edge, leaving the outer edges to the shoulders
		var span := UV_DASHED if k < lanes - 1 else UV_PLAIN
		top.band(strip.rail(strip_offsets(layout, k, count), span.x, v_scale),
				strip.rail(strip_offsets(layout, k + 1, count), span.y, v_scale))

	for c in range(layout.chains.size()):
		if layout.chains[c].size() > 2:
			continue
		var side := layout.sides[c]
		var shoulders := strip_shoulders(layout, side, count)
		var edge := strip_offsets(layout, lanes if side > 0 else 0, count)
		add_shoulder(top, strip, edge, shoulders[0], shoulders[1], side, v_scale)


## Side road stop rows, corners and the area between them and the through road
func add_side(top: Builder, layout: Layout, chain_index: int, strip: Spine, density: float) -> void:
	var chain := layout.chains[chain_index]
	var outline := PackedVector3Array()
	var outline_ups := PackedVector3Array()
	for k in range(chain.size() - 1):
		var p := layout.arms[chain[k]]
		var q := layout.arms[chain[k + 1]]
		var corner := corner_spine(p, q, density)
		var count := corner.pos.size()
		var shoulders := corner_shoulders(p, q, count)
		var v_scale := 1.0 / (4.0 * p.rp.lane_width)
		add_shoulder(top, corner, filled(0.0, count), shoulders[0], shoulders[1], 1, v_scale)
		outline.append_array(corner.pos)
		outline_ups.append_array(corner.up)
	for k in range(1, chain.size() - 1):
		add_stop_row(top, layout.arms[chain[k]])

	# Through road edge back to the start, without the corner ends already in the outline
	var side := layout.sides[chain_index]
	var lanes := layout.arms[layout.first].lane_ids.size()
	var edge := strip_offsets(layout, lanes if side > 0 else 0, strip.pos.size())
	var order := range(strip.pos.size() - 2, 0, -1) if chain_index == 0 else range(1, strip.pos.size() - 1)
	for i in order:
		outline.append(strip.pos[i] + strip.right[i] * edge[i])
		outline_ups.append(strip.up[i])
	add_fill(top, outline, outline_ups, 1.0 / (4.0 * layout.arms[layout.first].rp.lane_width))


## Straight stretch from a side road RoadPoint to its stop line, lanes textured like the road
## segment except the lanes entering, which get the stop line
func add_stop_row(top: Builder, arm: Arm) -> void:
	var edge := arm.rp
	var spine := Spine.new()
	spine.add(arm.origin, arm.right, arm.up)
	spine.add(arm.point(0.0, arm.mouth), arm.right, arm.up)
	var v_scale := 1.0 / (4.0 * edge.lane_width)
	var uv_mid := UV_COLUMN * SegGeo.UV_MID_SHOULDER

	var entering := {}
	for lane in _directional_lanes(edge, _entering_dir(arm.facing as _IntersectNGonFacing)):
		entering[lane["index"]] = true

	for k in range(arm.lane_ids.size()):
		var lane_id := arm.lane_ids[k]
		var left := spine.rail(filled(arm.bounds[k], 2), 0.0, v_scale)
		var right := spine.rail(filled(arm.bounds[k + 1], 2), 0.0, v_scale)
		if entering.has(lane_id):
			# Shoulder span laid along the lane turns its edge line into a stop line
			var across := edge.lane_width * v_scale
			left.uvs = PackedVector2Array([Vector2(uv_mid, 0.0), Vector2(UV_COLUMN, 0.0)])
			right.uvs = PackedVector2Array([Vector2(uv_mid, across), Vector2(UV_COLUMN, across)])
		else:
			var span := lane_span(edge, lane_id)
			# Span starts on the RoadPoint +x side, which is the left looking in when facing away
			if arm.facing != _IntersectNGonFacing.AWAY:
				span = Vector2(span.y, span.x)
			for i in range(2):
				left.uvs[i] = Vector2(span.x, left.uvs[i].y)
				right.uvs[i] = Vector2(span.y, right.uvs[i].y)
		top.band(left, right)

	var gutters := PackedVector2Array([arm.gutter, arm.gutter])
	add_shoulder(top, spine, filled(arm.bounds[0], 2), filled(arm.shoulder.x, 2), gutters, -1, v_scale)
	var right_edge := filled(arm.bounds[arm.bounds.size() - 1], 2)
	add_shoulder(top, spine, right_edge, filled(arm.shoulder.y, 2), gutters, 1, v_scale)


## Shoulder and sloped gutter beside a road edge, on side -1 for left or 1 for right of the spine
func add_shoulder(
		top: Builder,
		spine: Spine,
		edge: PackedFloat32Array,
		widths: PackedFloat32Array,
		gutters: PackedVector2Array,
		side: int,
		v_scale: float) -> void:
	var outer := PackedFloat32Array()
	var lip := PackedFloat32Array()
	var drop := PackedFloat32Array()
	for i in range(edge.size()):
		outer.append(edge[i] + side * widths[i])
		lip.append(outer[i] + side * gutters[i].x)
		drop.append(gutters[i].y)
	var uv_mid := UV_COLUMN * SegGeo.UV_MID_SHOULDER
	top.band(spine.rail(edge, UV_COLUMN, v_scale), spine.rail(outer, uv_mid, v_scale))

	var slope_top := spine.rail(outer, uv_mid, v_scale)
	var slope_lip := spine.rail(lip, 0.0, v_scale, drop)
	set_slope_normals(spine, slope_top, slope_lip)
	top.band(slope_top, slope_lip)

	var rim := Rail.new()
	rim.pts = slope_lip.pts
	rim.ups = slope_lip.ups
	for i in range(spine.pos.size()):
		rim.normals.append(spine.right[i] * side)
	top.rims.append(rim)


## Plain asphalt filling an outline, like the area between corners and the through road
func add_fill(top: Builder, outline: PackedVector3Array, ups: PackedVector3Array, v_scale: float) -> void:
	var flat := PackedVector2Array()
	var low := Vector2(INF, INF)
	var high := -low
	for point in outline:
		var xz := Vector2(point.x, point.z)
		flat.append(xz)
		low = low.min(xz)
		high = high.max(xz)
	var tris := Geometry2D.triangulate_polygon(flat)
	if tris.is_empty():
		push_warning("Junction outline crosses itself, leaving the area open - move the edges further out")
		return

	var size := (high - low).max(Vector2(0.001, 0.001))
	for i in range(0, tris.size(), 3):
		var pts := []
		var uvs := []
		var normals := []
		for j in range(3):
			var id := tris[i + j]
			pts.append(outline[id])
			var u := lerpf(UV_PLAIN.x, UV_PLAIN.y, (flat[id].x - low.x) / size.x)
			uvs.append(Vector2(u, flat[id].y * v_scale))
			normals.append(ups[id])
		top.tri(pts, uvs, normals, normals)


## Top surface dropped by thickness, with rims down from the gutter lips
func build_underside(top: Builder, thickness: float) -> Builder:
	# One UV tile spans four default-width lanes, like segment undersides
	var uv_scale := 1.0 / (4.0 * RoadPoint.DEFAULT_LANE_WIDTH)
	var under := Builder.new()
	for i in range(0, top.corners.size(), 3):
		var pts := []
		var uvs := []
		var normals := []
		for j in range(3):
			var point := top.corners[i + j] - top.ups[i + j] * thickness
			pts.append(point)
			uvs.append(Vector2(point.x, point.z) * uv_scale)
			normals.append(-top.ups[i + j])
		under.tri(pts, uvs, normals, normals)

	var depth := thickness * uv_scale
	for rim in top.rims:
		var run := 0.0
		for i in range(rim.pts.size() - 1):
			var j := i + 1
			var width := rim.pts[i].distance_to(rim.pts[j])
			var low_i := rim.pts[i] - rim.ups[i] * thickness
			var low_j := rim.pts[j] - rim.ups[j] * thickness
			var u_i := run * uv_scale
			var u_j := (run + width) * uv_scale
			var normals := [rim.normals[i], rim.normals[j], rim.normals[j]]
			under.tri([rim.pts[i], rim.pts[j], low_j], [Vector2(u_i, 0.0), Vector2(u_j, 0.0), Vector2(u_j, depth)],
					normals, normals)
			normals = [rim.normals[i], rim.normals[j], rim.normals[i]]
			under.tri([rim.pts[i], low_j, low_i], [Vector2(u_i, 0.0), Vector2(u_j, depth), Vector2(u_i, depth)],
					normals, normals)
			run += width
	return under


## Normals of the sloped band between two rails along a spine, facing up
func set_slope_normals(spine: Spine, inner: Rail, outer: Rail) -> void:
	var last := spine.pos.size() - 1
	for i in range(spine.pos.size()):
		var along := spine.pos[mini(i + 1, last)] - spine.pos[maxi(i - 1, 0)]
		var normal := along.cross(outer.pts[i] - inner.pts[i]).normalized()
		if normal.is_zero_approx():
			normal = spine.up[i]
		elif normal.dot(spine.up[i]) < 0.0:
			normal = -normal
		inner.normals[i] = normal
		outer.normals[i] = normal


## Texture U span of a RoadPoint lane like RoadSegment, starting on the RoadPoint +x side
func lane_span(edge: RoadPoint, lane_id: int) -> Vector2:
	var type := RoadPoint.LaneType.NO_MARKING
	if lane_id < edge.lanes.size():
		type = edge.lanes[lane_id]
	var start: float = UV_COLUMN * RoadSegment.uv_mul[type]
	var span := Vector2(start, start + UV_COLUMN)
	var flipped := type in [RoadPoint.LaneType.TWO_WAY, RoadPoint.LaneType.ONE_WAY]
	if (edge.traffic_dir[lane_id] == RoadPoint.LaneDir.REVERSE) != flipped:
		span = Vector2(span.y, span.x)
	return span


func filled(value: float, count: int) -> PackedFloat32Array:
	var values := PackedFloat32Array()
	values.resize(count)
	values.fill(value)
	return values

#endregion
# ------------------------------------------------------------------------------
