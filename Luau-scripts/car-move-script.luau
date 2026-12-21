--!strict

type SegmentCubic = {
  p0: Vector,
  cp1: Vector,
  cp2: Vector,
  p3: Vector,
  length: number,
  lutT: { number },
  lutDist: { number },
}

export type CarMoveScript = {
  trackList: PropertyList?,
  roundCornerProp: Property<number>?,
  carPositionProp: Property<number>?,
  carXProp: Property<number>?,
  carYProp: Property<number>?,
  carAngleProp: Property<number>?,
  segments: { SegmentCubic },
  totalLength: number,
  lastLen: number,
  lastRoundCorner: number,
  lastCarPosition: number,
}

local ARC_STEPS = 32

local STRAIGHT_ANGLE_THRESHOLD_DEG = 20

local function dist(a: Vector, b: Vector): number
  local dx = b.x - a.x
  local dy = b.y - a.y
  return math.sqrt(dx * dx + dy * dy)
end

local function lerpVec(a: Vector, b: Vector, t: number): Vector
  return Vector.xy(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
end

local function cornerFillets(
  prevPt: Vector,
  cornerPt: Vector,
  nextPt: Vector,
  roundCornerPx: number
): (Vector, Vector)
  if roundCornerPx <= 0.0001 then
    return cornerPt, cornerPt
  end

  local v1x = prevPt.x - cornerPt.x
  local v1y = prevPt.y - cornerPt.y
  local v2x = nextPt.x - cornerPt.x
  local v2y = nextPt.y - cornerPt.y

  local d1 = math.sqrt(v1x * v1x + v1y * v1y)
  local d2 = math.sqrt(v2x * v2x + v2y * v2y)
  if d1 <= 0.0001 or d2 <= 0.0001 then
    return cornerPt, cornerPt
  end

  local dot = math.clamp((v1x * v2x + v1y * v2y) / (d1 * d2), -1.0, 1.0)
  local angle = math.acos(dot)
  local thresholdRad = math.rad(STRAIGHT_ANGLE_THRESHOLD_DEG)

  if angle <= thresholdRad or (math.pi - angle) <= thresholdRad then
    return cornerPt, cornerPt
  end

  local maxCut = math.min(d1, d2) * 0.45
  local cut = math.min(maxCut, math.max(0, roundCornerPx))
  if cut <= 0.0001 then
    return cornerPt, cornerPt
  end

  local entryPt = Vector.xy(
    cornerPt.x - (cornerPt.x - prevPt.x) / d1 * cut,
    cornerPt.y - (cornerPt.y - prevPt.y) / d1 * cut
  )
  local exitPt = Vector.xy(
    cornerPt.x + (nextPt.x - cornerPt.x) / d2 * cut,
    cornerPt.y + (nextPt.y - cornerPt.y) / d2 * cut
  )
  return entryPt, exitPt
end

local function evalCubicPoint(
  p0: Vector,
  cp1: Vector,
  cp2: Vector,
  p3: Vector,
  t: number
): Vector
  local u = 1.0 - t
  local tt = t * t
  local uu = u * u
  local uuu = uu * u
  local ttt = tt * t

  local x = uuu * p0.x
    + 3.0 * uu * t * cp1.x
    + 3.0 * u * tt * cp2.x
    + ttt * p3.x
  local y = uuu * p0.y
    + 3.0 * uu * t * cp1.y
    + 3.0 * u * tt * cp2.y
    + ttt * p3.y
  return Vector.xy(x, y)
end

local function evalCubicTangent(
  p0: Vector,
  cp1: Vector,
  cp2: Vector,
  p3: Vector,
  t: number
): Vector
  local u = 1.0 - t
  local a = 3.0 * u * u
  local b = 6.0 * u * t
  local c = 3.0 * t * t

  local dx = a * (cp1.x - p0.x) + b * (cp2.x - cp1.x) + c * (p3.x - cp2.x)
  local dy = a * (cp1.y - p0.y) + b * (cp2.y - cp1.y) + c * (p3.y - cp2.y)
  return Vector.xy(dx, dy)
end

local function buildCubicLut(
  p0: Vector,
  cp1: Vector,
  cp2: Vector,
  p3: Vector
): (number, { number }, { number })
  local lutT: { number } = { 0 }
  local lutDist: { number } = { 0 }
  local prevPt = p0
  local acc = 0

  for s = 1, ARC_STEPS do
    local t = s / ARC_STEPS
    local pt = evalCubicPoint(p0, cp1, cp2, p3, t)
    acc += dist(prevPt, pt)
    table.insert(lutT, t)
    table.insert(lutDist, acc)
    prevPt = pt
  end

  return acc, lutT, lutDist
end

local function distToCubicT(seg: SegmentCubic, targetLocalDist: number): number
  local lutDist: { number }? = seg.lutDist
  local lutT: { number }? = seg.lutT
  if seg.length <= 0.0001 or not lutDist or not lutT then
    return 0
  end

  local clampedDist = math.clamp(targetLocalDist, 0, seg.length)
  for i = 2, #lutDist do
    local d1 = lutDist[i]
    if clampedDist <= d1 then
      local d0 = lutDist[i - 1]
      local span = d1 - d0
      local alpha = if span > 0.00001 then (clampedDist - d0) / span else 0
      return lutT[i - 1] + (lutT[i] - lutT[i - 1]) * alpha
    end
  end

  return 1.0
end

local function rebuildSegments(
  list: PropertyList,
  roundCorner: number
): ({ SegmentCubic }, number)
  local points: { Vector } = {}
  for i = 1, list.length do
    local item = list[i]
    if item then
      local xProp = item:getNumber('x')
      local yProp = item:getNumber('y')
      if xProp and yProp then
        table.insert(points, Vector.xy(xProp.value, yProp.value))
      end
    end
  end

  local count = #points
  if count < 2 then
    return {}, 0
  end

  local segments: { SegmentCubic } = {}
  local totalLength = 0
  local prevExit = points[1]

  for i = 2, count do
    local pStart = points[i - 1]
    local pEnd = points[i]
    local segEntry = if i == 2 then pStart else prevExit
    local segEnd = pEnd
    local nextEntry = pEnd
    local nextExit = pEnd

    if i < count and roundCorner > 0.0001 then
      local afterEnd = points[i + 1]
      local cIn, cOut = cornerFillets(pStart, pEnd, afterEnd, roundCorner)
      segEnd = cIn
      nextEntry = cIn
      nextExit = cOut
    end

    if dist(segEntry, segEnd) > 0.0001 then
      local cp1 = lerpVec(segEntry, segEnd, 1.0 / 3.0)
      local cp2 = lerpVec(segEntry, segEnd, 2.0 / 3.0)
      local segLen, lutT, lutDist = buildCubicLut(segEntry, cp1, cp2, segEnd)
      table.insert(segments, {
        p0 = segEntry,
        cp1 = cp1,
        cp2 = cp2,
        p3 = segEnd,
        length = segLen,
        lutT = lutT,
        lutDist = lutDist,
      })
      totalLength += segLen
    end

    if i < count and dist(nextEntry, nextExit) > 0.0001 then
      local cp1 = lerpVec(nextEntry, pEnd, 2.0 / 3.0)
      local cp2 = lerpVec(nextExit, pEnd, 2.0 / 3.0)
      local arcLen, lutT, lutDist = buildCubicLut(nextEntry, cp1, cp2, nextExit)
      table.insert(segments, {
        p0 = nextEntry,
        cp1 = cp1,
        cp2 = cp2,
        p3 = nextExit,
        length = arcLen,
        lutT = lutT,
        lutDist = lutDist,
      })
      totalLength += arcLen
      prevExit = nextExit
    else
      prevExit = segEnd
    end
  end

  return segments, totalLength
end

local function updateCarTransform(self: CarMoveScript, carPos: number)
  if #self.segments == 0 or self.totalLength <= 0.0001 then
    return
  end

  local progress = math.clamp(carPos / 100, 0, 1)
  local targetDist = progress * self.totalLength
  local accDist = 0
  local segIndex = #self.segments
  local localT = 1.0

  for idx, seg in ipairs(self.segments) do
    if targetDist <= accDist + seg.length or idx == #self.segments then
      segIndex = idx
      localT = distToCubicT(seg, targetDist - accDist)
      break
    end
    accDist += seg.length
  end

  local seg = self.segments[segIndex]
  local carPt = evalCubicPoint(seg.p0, seg.cp1, seg.cp2, seg.p3, localT)
  local tangent = evalCubicTangent(seg.p0, seg.cp1, seg.cp2, seg.p3, localT)
  local angleDeg = math.deg(math.atan2(tangent.y, tangent.x))

  if self.carXProp then
    self.carXProp.value = carPt.x
  end
  if self.carYProp then
    self.carYProp.value = carPt.y
  end
  if self.carAngleProp then
    self.carAngleProp.value = angleDeg
  end
end

function init(self: CarMoveScript, context: Context): boolean
  self.segments = {}
  self.totalLength = 0
  self.lastLen = -1
  self.lastRoundCorner = -1
  self.lastCarPosition = -1

  local vm = context:viewModel()
  if vm then
    self.trackList = vm:getList('trkpts')
    self.roundCornerProp = vm:getNumber('roundCorner')
    self.carPositionProp = vm:getNumber('carPosition')
    self.carXProp = vm:getNumber('carX')
    self.carYProp = vm:getNumber('carY')
    self.carAngleProp = vm:getNumber('carAngle')
  end

  return true
end

function advance(self: CarMoveScript, seconds: number): boolean
  local list = self.trackList
  local rawLen = if list then list.length else 0
  local roundCorner = if self.roundCornerProp
    then math.max(0, self.roundCornerProp.value)
    else 0
  local carPos = if self.carPositionProp
    then self.carPositionProp.value
    else 0

  local geometryChanged = (rawLen ~= self.lastLen)
    or (math.abs(roundCorner - self.lastRoundCorner) > 0.0001)

  if geometryChanged then
    self.lastLen = rawLen
    self.lastRoundCorner = roundCorner
    if list and rawLen >= 2 then
      self.segments, self.totalLength = rebuildSegments(list, roundCorner)
    else
      self.segments = {}
      self.totalLength = 0
    end
    self.lastCarPosition = -1
  end

  if math.abs(carPos - self.lastCarPosition) > 0.0001 or geometryChanged then
    self.lastCarPosition = carPos
    updateCarTransform(self, carPos)
  end

  return true
end

return function(): Node<CarMoveScript>
  return {
    trackList = nil,
    roundCornerProp = nil,
    carPositionProp = nil,
    carXProp = nil,
    carYProp = nil,
    carAngleProp = nil,
    segments = {},
    totalLength = 0,
    lastLen = -1,
    lastRoundCorner = -1,
    lastCarPosition = -1,
    init = init,
    advance = advance,
  }
end