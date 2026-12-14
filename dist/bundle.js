// src/game.ts
import * as THREE3 from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVH.js
import { Box3 as Box33 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/Constants.js
var CENTER = 0;
var AVERAGE = 1;
var SAH = 2;
var CONTAINED = 2;
var PRIMITIVE_INTERSECT_COST = 1.25;
var TRAVERSAL_COST = 1;
var BYTES_PER_NODE = 6 * 4 + 4 + 4;
var UINT32_PER_NODE = BYTES_PER_NODE / 4;
var IS_LEAFNODE_FLAG = 65535;
var LEAFNODE_MASK_32 = IS_LEAFNODE_FLAG << 16;
var FLOAT32_EPSILON = Math.pow(2, -24);
var SKIP_GENERATION = /* @__PURE__ */ Symbol("SKIP_GENERATION");
var DEFAULT_OPTIONS = {
  strategy: CENTER,
  maxDepth: 40,
  targetLeafSize: 10,
  useSharedArrayBuffer: false,
  setBoundingBox: true,
  onProgress: null,
  indirect: false,
  verbose: true,
  range: null,
  [SKIP_GENERATION]: false
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ArrayBoxUtilities.js
function arrayToBox(nodeIndex32, array, target) {
  target.min.x = array[nodeIndex32];
  target.min.y = array[nodeIndex32 + 1];
  target.min.z = array[nodeIndex32 + 2];
  target.max.x = array[nodeIndex32 + 3];
  target.max.y = array[nodeIndex32 + 4];
  target.max.z = array[nodeIndex32 + 5];
  return target;
}
function getLongestEdgeIndex(bounds) {
  let splitDimIdx = -1;
  let splitDist = -Infinity;
  for (let i = 0; i < 3; i++) {
    const dist = bounds[i + 3] - bounds[i];
    if (dist > splitDist) {
      splitDist = dist;
      splitDimIdx = i;
    }
  }
  return splitDimIdx;
}
function expandByPrimitiveBounds(startIndex, primitiveBounds, bounds) {
  for (let d = 0; d < 3; d++) {
    const tCenter = primitiveBounds[startIndex + 2 * d];
    const tHalf = primitiveBounds[startIndex + 2 * d + 1];
    const tMin = tCenter - tHalf;
    const tMax = tCenter + tHalf;
    if (tMin < bounds[d]) {
      bounds[d] = tMin;
    }
    if (tMax > bounds[d + 3]) {
      bounds[d + 3] = tMax;
    }
  }
}
function computeSurfaceArea(bounds) {
  const d0 = bounds[3] - bounds[0];
  const d1 = bounds[4] - bounds[1];
  const d2 = bounds[5] - bounds[2];
  return 2 * (d0 * d1 + d1 * d2 + d2 * d0);
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/nodeBufferUtils.js
function IS_LEAF(n16, uint16Array) {
  return uint16Array[n16 + 15] === IS_LEAFNODE_FLAG;
}
function OFFSET(n32, uint32Array) {
  return uint32Array[n32 + 6];
}
function COUNT(n16, uint16Array) {
  return uint16Array[n16 + 14];
}
function LEFT_NODE(n32) {
  return n32 + UINT32_PER_NODE;
}
function RIGHT_NODE(n32, uint32Array) {
  const relativeOffset = uint32Array[n32 + 6];
  return n32 + relativeOffset * UINT32_PER_NODE;
}
function SPLIT_AXIS(n32, uint32Array) {
  return uint32Array[n32 + 7];
}
function BOUNDING_DATA_INDEX(n32) {
  return n32;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/computeBoundsUtils.js
function getBounds(primitiveBounds, offset, count, target, centroidTarget) {
  let minx = Infinity;
  let miny = Infinity;
  let minz = Infinity;
  let maxx = -Infinity;
  let maxy = -Infinity;
  let maxz = -Infinity;
  let cminx = Infinity;
  let cminy = Infinity;
  let cminz = Infinity;
  let cmaxx = -Infinity;
  let cmaxy = -Infinity;
  let cmaxz = -Infinity;
  const boundsOffset = primitiveBounds.offset || 0;
  for (let i = (offset - boundsOffset) * 6, end = (offset + count - boundsOffset) * 6; i < end; i += 6) {
    const cx = primitiveBounds[i + 0];
    const hx = primitiveBounds[i + 1];
    const lx = cx - hx;
    const rx = cx + hx;
    if (lx < minx) minx = lx;
    if (rx > maxx) maxx = rx;
    if (cx < cminx) cminx = cx;
    if (cx > cmaxx) cmaxx = cx;
    const cy = primitiveBounds[i + 2];
    const hy = primitiveBounds[i + 3];
    const ly = cy - hy;
    const ry = cy + hy;
    if (ly < miny) miny = ly;
    if (ry > maxy) maxy = ry;
    if (cy < cminy) cminy = cy;
    if (cy > cmaxy) cmaxy = cy;
    const cz = primitiveBounds[i + 4];
    const hz = primitiveBounds[i + 5];
    const lz = cz - hz;
    const rz = cz + hz;
    if (lz < minz) minz = lz;
    if (rz > maxz) maxz = rz;
    if (cz < cminz) cminz = cz;
    if (cz > cmaxz) cmaxz = cz;
  }
  target[0] = minx;
  target[1] = miny;
  target[2] = minz;
  target[3] = maxx;
  target[4] = maxy;
  target[5] = maxz;
  centroidTarget[0] = cminx;
  centroidTarget[1] = cminy;
  centroidTarget[2] = cminz;
  centroidTarget[3] = cmaxx;
  centroidTarget[4] = cmaxy;
  centroidTarget[5] = cmaxz;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/splitUtils.js
var BIN_COUNT = 8;
var SWEEP_COUNT = 8;
var binCounts = /* @__PURE__ */ new Int32Array(BIN_COUNT);
var binBounds = /* @__PURE__ */ new Float32Array(BIN_COUNT * 6);
var binRightBounds = /* @__PURE__ */ new Float32Array(BIN_COUNT * 6);
var leftBounds = /* @__PURE__ */ new Float32Array(6);
var rightBounds = /* @__PURE__ */ new Float32Array(6);
var sweepOrder = /* @__PURE__ */ new Int32Array(SWEEP_COUNT);
var sweepRightBounds = /* @__PURE__ */ new Float32Array(SWEEP_COUNT * 6);
function expandBoundsAt(startIndex, primitiveBounds, bounds, offset) {
  for (let d = 0; d < 3; d++) {
    const center = primitiveBounds[startIndex + 2 * d];
    const half = primitiveBounds[startIndex + 2 * d + 1];
    const min = center - half;
    const max = center + half;
    if (min < bounds[offset + d]) bounds[offset + d] = min;
    if (max > bounds[offset + d + 3]) bounds[offset + d + 3] = max;
  }
}
function computeSurfaceAreaAt(array, offset) {
  const d0 = array[offset + 3] - array[offset];
  const d1 = array[offset + 4] - array[offset + 1];
  const d2 = array[offset + 5] - array[offset + 2];
  return 2 * (d0 * d1 + d1 * d2 + d2 * d0);
}
function getOptimalSplit(nodeBoundingData, centroidBoundingData, primitiveBounds, offset, count, strategy) {
  let axis = -1;
  let pos = 0;
  if (strategy === CENTER) {
    axis = getLongestEdgeIndex(centroidBoundingData);
    if (axis !== -1) {
      pos = (centroidBoundingData[axis] + centroidBoundingData[axis + 3]) / 2;
    }
  } else if (strategy === AVERAGE) {
    axis = getLongestEdgeIndex(nodeBoundingData);
    if (axis !== -1) {
      pos = getAverage(primitiveBounds, offset, count, axis);
    }
  } else if (strategy === SAH) {
    const rootSurfaceArea = computeSurfaceArea(nodeBoundingData);
    let bestCost = PRIMITIVE_INTERSECT_COST * count;
    const boundsOffset = primitiveBounds.offset || 0;
    const cStart = (offset - boundsOffset) * 6;
    const cEnd = (offset + count - boundsOffset) * 6;
    for (let a = 0; a < 3; a++) {
      const axisLeft = centroidBoundingData[a];
      const axisRight = centroidBoundingData[a + 3];
      const axisLength = axisRight - axisLeft;
      const binWidth = axisLength / BIN_COUNT;
      if (count < SWEEP_COUNT) {
        for (let i = 0; i < count; i++) {
          const c = cStart + i * 6;
          const center = primitiveBounds[c + 2 * a];
          let j = i;
          while (j > 0 && primitiveBounds[sweepOrder[j - 1] + 2 * a] > center) {
            sweepOrder[j] = sweepOrder[j - 1];
            j--;
          }
          sweepOrder[j] = c;
        }
        for (let d = 0; d < 3; d++) {
          leftBounds[d] = Infinity;
          leftBounds[d + 3] = -Infinity;
          rightBounds[d] = Infinity;
          rightBounds[d + 3] = -Infinity;
        }
        for (let i = count - 1; i >= 0; i--) {
          expandByPrimitiveBounds(sweepOrder[i], primitiveBounds, rightBounds);
          sweepRightBounds.set(rightBounds, i * 6);
        }
        for (let i = 0; i < count - 1; i++) {
          expandByPrimitiveBounds(sweepOrder[i], primitiveBounds, leftBounds);
          const candidate = primitiveBounds[sweepOrder[i + 1] + 2 * a];
          if (primitiveBounds[sweepOrder[i] + 2 * a] === candidate) {
            continue;
          }
          const leftCount = i + 1;
          const rightCount = count - leftCount;
          const leftProb = computeSurfaceArea(leftBounds) / rootSurfaceArea;
          const rightProb = computeSurfaceAreaAt(sweepRightBounds, leftCount * 6) / rootSurfaceArea;
          const cost = TRAVERSAL_COST + PRIMITIVE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);
          if (cost < bestCost) {
            axis = a;
            bestCost = cost;
            pos = candidate;
          }
        }
      } else {
        for (let i = 0; i < BIN_COUNT; i++) {
          binCounts[i] = 0;
          for (let d = 0; d < 3; d++) {
            binBounds[i * 6 + d] = Infinity;
            binBounds[i * 6 + d + 3] = -Infinity;
          }
        }
        for (let c = cStart; c < cEnd; c += 6) {
          const triCenter = primitiveBounds[c + 2 * a];
          const relativeCenter = triCenter - axisLeft;
          let binIndex = ~~(relativeCenter / binWidth);
          if (binIndex >= BIN_COUNT) binIndex = BIN_COUNT - 1;
          binCounts[binIndex]++;
          expandBoundsAt(c, primitiveBounds, binBounds, binIndex * 6);
        }
        const last = (BIN_COUNT - 1) * 6;
        for (let d = 0; d < 6; d++) {
          binRightBounds[last + d] = binBounds[last + d];
        }
        for (let i = BIN_COUNT - 2; i >= 0; i--) {
          const o = i * 6;
          const next = o + 6;
          for (let d = 0; d < 3; d++) {
            binRightBounds[o + d] = Math.min(binBounds[o + d], binRightBounds[next + d]);
            binRightBounds[o + d + 3] = Math.max(binBounds[o + d + 3], binRightBounds[next + d + 3]);
          }
        }
        let leftCount = 0;
        for (let i = 0; i < BIN_COUNT - 1; i++) {
          const o = i * 6;
          const binCount = binCounts[i];
          if (binCount !== 0) {
            for (let d = 0; d < 3; d++) {
              if (leftCount === 0) {
                leftBounds[d] = binBounds[o + d];
                leftBounds[d + 3] = binBounds[o + d + 3];
              } else {
                leftBounds[d] = Math.min(leftBounds[d], binBounds[o + d]);
                leftBounds[d + 3] = Math.max(leftBounds[d + 3], binBounds[o + d + 3]);
              }
            }
          }
          leftCount += binCount;
          let leftProb = 0;
          let rightProb = 0;
          if (leftCount !== 0) {
            leftProb = computeSurfaceArea(leftBounds) / rootSurfaceArea;
          }
          const rightCount = count - leftCount;
          if (rightCount !== 0) {
            rightProb = computeSurfaceAreaAt(binRightBounds, o + 6) / rootSurfaceArea;
          }
          const cost = TRAVERSAL_COST + PRIMITIVE_INTERSECT_COST * (leftProb * leftCount + rightProb * rightCount);
          if (cost < bestCost) {
            axis = a;
            bestCost = cost;
            pos = axisLeft + binWidth + i * binWidth;
          }
        }
      }
    }
  } else {
    console.warn(`BVH: Invalid build strategy value ${strategy} used.`);
  }
  return { axis, pos };
}
function getAverage(primitiveBounds, offset, count, axis) {
  let avg = 0;
  const boundsOffset = primitiveBounds.offset;
  for (let i = offset, end = offset + count; i < end; i++) {
    avg += primitiveBounds[(i - boundsOffset) * 6 + axis * 2];
  }
  return avg / count;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/sortUtils.js
function partition(buffer, stride, primitiveBounds, offset, count, split) {
  let left = offset;
  let right = offset + count - 1;
  const pos = split.pos;
  const axisOffset = split.axis * 2;
  const boundsOffset = primitiveBounds.offset || 0;
  while (true) {
    while (left <= right && primitiveBounds[(left - boundsOffset) * 6 + axisOffset] < pos) {
      left++;
    }
    while (left <= right && primitiveBounds[(right - boundsOffset) * 6 + axisOffset] >= pos) {
      right--;
    }
    if (left < right) {
      for (let i = 0; i < stride; i++) {
        let t0 = buffer[left * stride + i];
        buffer[left * stride + i] = buffer[right * stride + i];
        buffer[right * stride + i] = t0;
      }
      for (let i = 0; i < 6; i++) {
        const l = left - boundsOffset;
        const r = right - boundsOffset;
        const tb = primitiveBounds[l * 6 + i];
        primitiveBounds[l * 6 + i] = primitiveBounds[r * 6 + i];
        primitiveBounds[r * 6 + i] = tb;
      }
      left++;
      right--;
    } else {
      return left;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/buildTree.js
var MAX_POINTER = Math.pow(2, 32);
var _nodeBounds = /* @__PURE__ */ new Float32Array(6);
var _centroidBounds = /* @__PURE__ */ new Float32Array(6);
function buildTree(bvh, primitiveBounds, offset, count, options, loadRange) {
  const {
    maxDepth,
    verbose,
    targetLeafSize,
    _strictLeafSize = Infinity,
    strategy,
    onProgress,
    useSharedArrayBuffer = false
  } = options;
  const partitionBuffer = bvh.primitiveBuffer;
  const partitionStride = bvh.primitiveBufferStride;
  const BufferConstructor = useSharedArrayBuffer ? SharedArrayBuffer : ArrayBuffer;
  const buffer = new BufferConstructor(BYTES_PER_NODE * Math.max(1, 2 * Math.ceil(count) - 1));
  const float32Array = new Float32Array(buffer);
  const uint32Array = new Uint32Array(buffer);
  const uint16Array = new Uint16Array(buffer);
  let nodeCount = 0;
  let reachedMaxDepth = false;
  getBounds(primitiveBounds, offset, count, _nodeBounds, _centroidBounds);
  splitNode(offset, count, 0);
  return buffer.slice(0, nodeCount * BYTES_PER_NODE);
  function triggerProgress(primitivesProcessed) {
    if (onProgress) {
      onProgress((primitivesProcessed - loadRange.offset) / loadRange.count);
    }
  }
  function writeLeaf(node32, offset2, count2) {
    const node16 = node32 * 2;
    uint32Array[node32 + 6] = offset2;
    uint16Array[node16 + 14] = count2;
    uint16Array[node16 + 15] = IS_LEAFNODE_FLAG;
    triggerProgress(offset2 + count2);
  }
  function splitNode(offset2, count2, depth) {
    const nodeIndex = nodeCount++;
    const node32 = nodeIndex * UINT32_PER_NODE;
    float32Array.set(_nodeBounds, node32);
    if (!reachedMaxDepth && depth >= maxDepth) {
      reachedMaxDepth = true;
      if (verbose) {
        console.warn(`BVH: Max depth of ${maxDepth} reached when generating BVH. Consider increasing maxDepth.`);
      }
    }
    const mustSplit = count2 > _strictLeafSize;
    if (count2 <= targetLeafSize && !mustSplit || depth >= maxDepth) {
      writeLeaf(node32, offset2, count2);
      return;
    }
    const split = getOptimalSplit(_nodeBounds, _centroidBounds, primitiveBounds, offset2, count2, strategy);
    let splitOffset = split.axis === -1 ? -1 : partition(partitionBuffer, partitionStride, primitiveBounds, offset2, count2, split);
    if (split.axis === -1 || splitOffset === offset2 || splitOffset === offset2 + count2) {
      if (!mustSplit) {
        writeLeaf(node32, offset2, count2);
        return;
      }
      split.axis = Math.max(0, getLongestEdgeIndex(_nodeBounds));
      splitOffset = offset2 + Math.max(1, Math.floor(count2 / 2));
    }
    uint32Array[node32 + 7] = split.axis;
    const leftCount = splitOffset - offset2;
    getBounds(primitiveBounds, offset2, leftCount, _nodeBounds, _centroidBounds);
    splitNode(offset2, leftCount, depth + 1);
    const relativeRightIndex = nodeCount - nodeIndex;
    if (relativeRightIndex > MAX_POINTER) {
      throw new Error("MeshBVH: Cannot store relative child node offset greater than 32 bits.");
    }
    uint32Array[node32 + 6] = relativeRightIndex;
    const rightCount = count2 - leftCount;
    getBounds(primitiveBounds, splitOffset, rightCount, _nodeBounds, _centroidBounds);
    splitNode(splitOffset, rightCount, depth + 1);
  }
}
function buildPackedTree(bvh, options) {
  const rootRanges = bvh.getRootRanges(options.range);
  const firstRange = rootRanges[0];
  const lastRange = rootRanges[rootRanges.length - 1];
  const fullRange = {
    offset: firstRange.offset,
    count: lastRange.offset + lastRange.count - firstRange.offset
  };
  const primitiveBounds = new Float32Array(6 * fullRange.count);
  primitiveBounds.offset = fullRange.offset;
  bvh.computePrimitiveBounds(fullRange.offset, fullRange.count, primitiveBounds);
  bvh._roots = rootRanges.map((range) => {
    return buildTree(bvh, primitiveBounds, range.offset, range.count, options, fullRange);
  });
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/shapecast.js
import { Box3 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/PrimitivePool.js
var PrimitivePool = class {
  constructor(getNewPrimitive) {
    this._getNewPrimitive = getNewPrimitive;
    this._primitives = [];
  }
  getPrimitive() {
    const primitives = this._primitives;
    if (primitives.length === 0) {
      return this._getNewPrimitive();
    } else {
      return primitives.pop();
    }
  }
  releasePrimitive(primitive) {
    this._primitives.push(primitive);
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/BufferStack.js
var _BufferStack = class {
  constructor() {
    this.float32Array = null;
    this.uint16Array = null;
    this.uint32Array = null;
    const stack = [];
    let prevBuffer = null;
    this.setBuffer = (buffer) => {
      if (prevBuffer) {
        stack.push(prevBuffer);
      }
      prevBuffer = buffer;
      this.float32Array = new Float32Array(buffer);
      this.uint16Array = new Uint16Array(buffer);
      this.uint32Array = new Uint32Array(buffer);
    };
    this.clearBuffer = () => {
      prevBuffer = null;
      this.float32Array = null;
      this.uint16Array = null;
      this.uint32Array = null;
      if (stack.length !== 0) {
        this.setBuffer(stack.pop());
      }
    };
  }
};
var BufferStack = /* @__PURE__ */ new _BufferStack();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/shapecast.js
var _box1;
var _box2;
var boxStack = [];
var boxPool = /* @__PURE__ */ new PrimitivePool(() => new Box3());
function shapecast(bvh, root, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset) {
  _box1 = boxPool.getPrimitive();
  _box2 = boxPool.getPrimitive();
  boxStack.push(_box1, _box2);
  BufferStack.setBuffer(bvh._roots[root]);
  const result = shapecastTraverse(0, bvh.geometry, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset);
  BufferStack.clearBuffer();
  boxPool.releasePrimitive(_box1);
  boxPool.releasePrimitive(_box2);
  boxStack.pop();
  boxStack.pop();
  const length = boxStack.length;
  if (length > 0) {
    _box2 = boxStack[length - 1];
    _box1 = boxStack[length - 2];
  }
  return result;
}
function shapecastTraverse(nodeIndex32, geometry, intersectsBoundsFunc, intersectsRangeFunc, nodeScoreFunc = null, nodeIndexOffset = 0, depth = 0) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, _box1);
    return intersectsRangeFunc(offset, count, false, depth, nodeIndexOffset + nodeIndex32 / UINT32_PER_NODE, _box1);
  } else {
    let getLeftOffset = function(nodeIndex322) {
      const { uint16Array: uint16Array2, uint32Array: uint32Array2 } = BufferStack;
      let nodeIndex162 = nodeIndex322 * 2;
      while (!IS_LEAF(nodeIndex162, uint16Array2)) {
        nodeIndex322 = LEFT_NODE(nodeIndex322);
        nodeIndex162 = nodeIndex322 * 2;
      }
      return OFFSET(nodeIndex322, uint32Array2);
    }, getRightEndOffset = function(nodeIndex322) {
      const { uint16Array: uint16Array2, uint32Array: uint32Array2 } = BufferStack;
      let nodeIndex162 = nodeIndex322 * 2;
      while (!IS_LEAF(nodeIndex162, uint16Array2)) {
        nodeIndex322 = RIGHT_NODE(nodeIndex322, uint32Array2);
        nodeIndex162 = nodeIndex322 * 2;
      }
      return OFFSET(nodeIndex322, uint32Array2) + COUNT(nodeIndex162, uint16Array2);
    };
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    let c1 = left;
    let c2 = right;
    let score1, score2;
    let box1, box2;
    if (nodeScoreFunc) {
      box1 = _box1;
      box2 = _box2;
      arrayToBox(BOUNDING_DATA_INDEX(c1), float32Array, box1);
      arrayToBox(BOUNDING_DATA_INDEX(c2), float32Array, box2);
      score1 = nodeScoreFunc(box1);
      score2 = nodeScoreFunc(box2);
      if (score2 < score1) {
        c1 = right;
        c2 = left;
        const temp5 = score1;
        score1 = score2;
        score2 = temp5;
        box1 = box2;
      }
    }
    if (!box1) {
      box1 = _box1;
      arrayToBox(BOUNDING_DATA_INDEX(c1), float32Array, box1);
    }
    const isC1Leaf = IS_LEAF(c1 * 2, uint16Array);
    const c1Intersection = intersectsBoundsFunc(box1, isC1Leaf, score1, depth + 1, nodeIndexOffset + c1 / UINT32_PER_NODE);
    let c1StopTraversal;
    if (c1Intersection === CONTAINED) {
      const offset = getLeftOffset(c1);
      const end = getRightEndOffset(c1);
      const count = end - offset;
      c1StopTraversal = intersectsRangeFunc(offset, count, true, depth + 1, nodeIndexOffset + c1 / UINT32_PER_NODE, box1);
    } else {
      c1StopTraversal = c1Intersection && shapecastTraverse(
        c1,
        geometry,
        intersectsBoundsFunc,
        intersectsRangeFunc,
        nodeScoreFunc,
        nodeIndexOffset,
        depth + 1
      );
    }
    if (c1StopTraversal) return true;
    box2 = _box2;
    arrayToBox(BOUNDING_DATA_INDEX(c2), float32Array, box2);
    const isC2Leaf = IS_LEAF(c2 * 2, uint16Array);
    const c2Intersection = intersectsBoundsFunc(box2, isC2Leaf, score2, depth + 1, nodeIndexOffset + c2 / UINT32_PER_NODE);
    let c2StopTraversal;
    if (c2Intersection === CONTAINED) {
      const offset = getLeftOffset(c2);
      const end = getRightEndOffset(c2);
      const count = end - offset;
      c2StopTraversal = intersectsRangeFunc(offset, count, true, depth + 1, nodeIndexOffset + c2 / UINT32_PER_NODE, box2);
    } else {
      c2StopTraversal = c2Intersection && shapecastTraverse(
        c2,
        geometry,
        intersectsBoundsFunc,
        intersectsRangeFunc,
        nodeScoreFunc,
        nodeIndexOffset,
        depth + 1
      );
    }
    if (c2StopTraversal) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/bvhcast.js
import { Box3 as Box32, Matrix4 } from "three";
var _bufferStack1 = /* @__PURE__ */ new BufferStack.constructor();
var _bufferStack2 = /* @__PURE__ */ new BufferStack.constructor();
var _boxPool = /* @__PURE__ */ new PrimitivePool(() => new Box32());
var _leftBox1 = /* @__PURE__ */ new Box32();
var _rightBox1 = /* @__PURE__ */ new Box32();
var _leftBox2 = /* @__PURE__ */ new Box32();
var _rightBox2 = /* @__PURE__ */ new Box32();
var _active = false;
function bvhcast(bvh, otherBvh, matrixToLocal, intersectsRanges) {
  if (_active) {
    throw new Error("MeshBVH: Recursive calls to bvhcast not supported.");
  }
  _active = true;
  const roots = bvh._roots;
  const otherRoots = otherBvh._roots;
  let result;
  let nodeOffset1 = 0;
  let nodeOffset2 = 0;
  const invMat = new Matrix4().copy(matrixToLocal).invert();
  for (let i = 0, il = roots.length; i < il; i++) {
    _bufferStack1.setBuffer(roots[i]);
    nodeOffset2 = 0;
    const localBox = _boxPool.getPrimitive();
    arrayToBox(BOUNDING_DATA_INDEX(0), _bufferStack1.float32Array, localBox);
    localBox.applyMatrix4(invMat);
    for (let j = 0, jl = otherRoots.length; j < jl; j++) {
      _bufferStack2.setBuffer(otherRoots[j]);
      result = _traverse(
        0,
        0,
        matrixToLocal,
        invMat,
        intersectsRanges,
        nodeOffset1,
        nodeOffset2,
        0,
        0,
        localBox
      );
      _bufferStack2.clearBuffer();
      nodeOffset2 += otherRoots[j].byteLength / BYTES_PER_NODE;
      if (result) {
        break;
      }
    }
    _boxPool.releasePrimitive(localBox);
    _bufferStack1.clearBuffer();
    nodeOffset1 += roots[i].byteLength / BYTES_PER_NODE;
    if (result) {
      break;
    }
  }
  _active = false;
  return result;
}
function _traverse(node1Index32, node2Index32, matrix2to1, matrix1to2, intersectsRangesFunc, node1IndexOffset = 0, node2IndexOffset = 0, depth1 = 0, depth2 = 0, currBox = null, reversed = false) {
  let bufferStack1, bufferStack2;
  if (reversed) {
    bufferStack1 = _bufferStack2;
    bufferStack2 = _bufferStack1;
  } else {
    bufferStack1 = _bufferStack1;
    bufferStack2 = _bufferStack2;
  }
  const float32Array1 = bufferStack1.float32Array, uint32Array1 = bufferStack1.uint32Array, uint16Array1 = bufferStack1.uint16Array, float32Array2 = bufferStack2.float32Array, uint32Array2 = bufferStack2.uint32Array, uint16Array2 = bufferStack2.uint16Array;
  const node1Index16 = node1Index32 * 2;
  const node2Index16 = node2Index32 * 2;
  const isLeaf1 = IS_LEAF(node1Index16, uint16Array1);
  const isLeaf2 = IS_LEAF(node2Index16, uint16Array2);
  let result = false;
  if (isLeaf2 && isLeaf1) {
    if (reversed) {
      result = intersectsRangesFunc(
        OFFSET(node2Index32, uint32Array2),
        COUNT(node2Index32 * 2, uint16Array2),
        OFFSET(node1Index32, uint32Array1),
        COUNT(node1Index32 * 2, uint16Array1),
        depth2,
        node2IndexOffset + node2Index32 / UINT32_PER_NODE,
        depth1,
        node1IndexOffset + node1Index32 / UINT32_PER_NODE
      );
    } else {
      result = intersectsRangesFunc(
        OFFSET(node1Index32, uint32Array1),
        COUNT(node1Index32 * 2, uint16Array1),
        OFFSET(node2Index32, uint32Array2),
        COUNT(node2Index32 * 2, uint16Array2),
        depth1,
        node1IndexOffset + node1Index32 / UINT32_PER_NODE,
        depth2,
        node2IndexOffset + node2Index32 / UINT32_PER_NODE
      );
    }
  } else if (isLeaf2) {
    const newBox = _boxPool.getPrimitive();
    arrayToBox(BOUNDING_DATA_INDEX(node2Index32), float32Array2, newBox);
    newBox.applyMatrix4(matrix2to1);
    const cl1 = LEFT_NODE(node1Index32);
    const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
    arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
    arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
    const intersectCl1 = newBox.intersectsBox(_leftBox1);
    const intersectCr1 = newBox.intersectsBox(_rightBox1);
    result = intersectCl1 && _traverse(
      node2Index32,
      cl1,
      matrix1to2,
      matrix2to1,
      intersectsRangesFunc,
      node2IndexOffset,
      node1IndexOffset,
      depth2,
      depth1 + 1,
      newBox,
      !reversed
    ) || intersectCr1 && _traverse(
      node2Index32,
      cr1,
      matrix1to2,
      matrix2to1,
      intersectsRangesFunc,
      node2IndexOffset,
      node1IndexOffset,
      depth2,
      depth1 + 1,
      newBox,
      !reversed
    );
    _boxPool.releasePrimitive(newBox);
  } else {
    const cl2 = LEFT_NODE(node2Index32);
    const cr2 = RIGHT_NODE(node2Index32, uint32Array2);
    arrayToBox(BOUNDING_DATA_INDEX(cl2), float32Array2, _leftBox2);
    arrayToBox(BOUNDING_DATA_INDEX(cr2), float32Array2, _rightBox2);
    const leftIntersects = currBox.intersectsBox(_leftBox2);
    const rightIntersects = currBox.intersectsBox(_rightBox2);
    if (leftIntersects && rightIntersects) {
      result = _traverse(
        node1Index32,
        cl2,
        matrix2to1,
        matrix1to2,
        intersectsRangesFunc,
        node1IndexOffset,
        node2IndexOffset,
        depth1,
        depth2 + 1,
        currBox,
        reversed
      ) || _traverse(
        node1Index32,
        cr2,
        matrix2to1,
        matrix1to2,
        intersectsRangesFunc,
        node1IndexOffset,
        node2IndexOffset,
        depth1,
        depth2 + 1,
        currBox,
        reversed
      );
    } else if (leftIntersects) {
      if (isLeaf1) {
        result = _traverse(
          node1Index32,
          cl2,
          matrix2to1,
          matrix1to2,
          intersectsRangesFunc,
          node1IndexOffset,
          node2IndexOffset,
          depth1,
          depth2 + 1,
          currBox,
          reversed
        );
      } else {
        const newBox = _boxPool.getPrimitive();
        newBox.copy(_leftBox2).applyMatrix4(matrix2to1);
        const cl1 = LEFT_NODE(node1Index32);
        const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
        arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
        arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
        const intersectCl1 = newBox.intersectsBox(_leftBox1);
        const intersectCr1 = newBox.intersectsBox(_rightBox1);
        result = intersectCl1 && _traverse(
          cl2,
          cl1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        ) || intersectCr1 && _traverse(
          cl2,
          cr1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        );
        _boxPool.releasePrimitive(newBox);
      }
    } else if (rightIntersects) {
      if (isLeaf1) {
        result = _traverse(
          node1Index32,
          cr2,
          matrix2to1,
          matrix1to2,
          intersectsRangesFunc,
          node1IndexOffset,
          node2IndexOffset,
          depth1,
          depth2 + 1,
          currBox,
          reversed
        );
      } else {
        const newBox = _boxPool.getPrimitive();
        newBox.copy(_rightBox2).applyMatrix4(matrix2to1);
        const cl1 = LEFT_NODE(node1Index32);
        const cr1 = RIGHT_NODE(node1Index32, uint32Array1);
        arrayToBox(BOUNDING_DATA_INDEX(cl1), float32Array1, _leftBox1);
        arrayToBox(BOUNDING_DATA_INDEX(cr1), float32Array1, _rightBox1);
        const intersectCl1 = newBox.intersectsBox(_leftBox1);
        const intersectCr1 = newBox.intersectsBox(_rightBox1);
        result = intersectCl1 && _traverse(
          cr2,
          cl1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        ) || intersectCr1 && _traverse(
          cr2,
          cr1,
          matrix1to2,
          matrix2to1,
          intersectsRangesFunc,
          node2IndexOffset,
          node1IndexOffset,
          depth2,
          depth1 + 1,
          newBox,
          !reversed
        );
        _boxPool.releasePrimitive(newBox);
      }
    }
  }
  return result;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVHTraversalHelper.js
var BVHTraversalHelper = new class {
  constructor() {
    let buffer = null;
    let uint32Array = null;
    let uint16Array = null;
    let traversing = false;
    this.root = null;
    this.buffer = null;
    this.uint32Array = null;
    this.uint16Array = null;
    this.setBVH = (bvh, root) => {
      if (traversing) {
        throw new Error("BVHTraversalHelper: cannot call setBVH during an active traversal.");
      }
      this.root = root;
      this.buffer = buffer = bvh._roots[root];
      this.uint16Array = uint16Array = new Uint16Array(buffer);
      this.uint32Array = uint32Array = new Uint32Array(buffer);
    };
    this.reset = () => {
      this.root = null;
      this.buffer = buffer = null;
      this.uint16Array = uint16Array = null;
      this.uint32Array = uint32Array = null;
    };
    this.getRangeStart = (node32Index) => {
      let node16Index = node32Index * 2;
      while (!IS_LEAF(node16Index, uint16Array)) {
        node32Index = LEFT_NODE(node32Index);
        node16Index = node32Index * 2;
      }
      return OFFSET(node32Index, uint32Array);
    };
    this.getRangeEnd = (node32Index) => {
      let node16Index = node32Index * 2;
      while (!IS_LEAF(node16Index, uint16Array)) {
        node32Index = RIGHT_NODE(node32Index, uint32Array);
        node16Index = node32Index * 2;
      }
      return OFFSET(node32Index, uint32Array) + COUNT(node16Index, uint16Array);
    };
    const walk = (callback, node32Index, depth) => {
      const node16Index = node32Index * 2;
      const isLeaf = IS_LEAF(node16Index, uint16Array);
      const stopTraversal = callback(depth, isLeaf, node32Index);
      if (!stopTraversal && !isLeaf) {
        const left = LEFT_NODE(node32Index);
        const right = RIGHT_NODE(node32Index, uint32Array);
        walk(callback, left, depth + 1);
        walk(callback, right, depth + 1);
      }
    };
    this.traverseBuffer = (callback) => {
      if (traversing) {
        throw new Error("BVHTraversalHelper: cannot start a traversal during an active traversal.");
      }
      traversing = true;
      try {
        walk(callback, 0, 0);
      } finally {
        traversing = false;
      }
    };
    this.traverse = (callback) => {
      this.traverseBuffer((depth, isLeaf, node32Index) => {
        if (isLeaf) {
          const node16Index = node32Index * 2;
          const offset = uint32Array[node32Index + 6];
          const count = uint16Array[node16Index + 14];
          return callback(depth, isLeaf, new Float32Array(buffer, node32Index * 4, 6), offset, count);
        } else {
          const splitAxis = SPLIT_AXIS(node32Index, uint32Array);
          return callback(depth, isLeaf, new Float32Array(buffer, node32Index * 4, 6), splitAxis);
        }
      });
    };
  }
}();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/BVH.js
var _tempBox = /* @__PURE__ */ new Box33();
var _tempBuffer = /* @__PURE__ */ new Float32Array(6);
var BVH = class {
  constructor() {
    this._roots = null;
    this.primitiveBuffer = null;
    this.primitiveBufferStride = null;
  }
  init(options) {
    options = {
      ...DEFAULT_OPTIONS,
      ...options
    };
    if ("maxLeafSize" in options) {
      console.warn('BVH: "maxLeafSize" option has been deprecated. Use "targetLeafSize", instead.');
      options = {
        ...options,
        targetLeafSize: options.maxLeafSize
      };
    }
    buildPackedTree(this, options);
  }
  getRootRanges() {
    throw new Error("BVH: getRootRanges() not implemented");
  }
  // write the i-th primitive bounds in a 6-value min / max format to the buffer
  // starting at the given "writeOffset"
  writePrimitiveBounds() {
    throw new Error("BVH: writePrimitiveBounds() not implemented");
  }
  // writes the union bounds of all primitives in the given range in a min / max format
  // to the buffer
  writePrimitiveRangeBounds(offset, count, targetBuffer, baseIndex) {
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;
    for (let i = offset, end = offset + count; i < end; i++) {
      this.writePrimitiveBounds(i, _tempBuffer, 0);
      const [lx, ly, lz, rx, ry, rz] = _tempBuffer;
      if (lx < minX) minX = lx;
      if (rx > maxX) maxX = rx;
      if (ly < minY) minY = ly;
      if (ry > maxY) maxY = ry;
      if (lz < minZ) minZ = lz;
      if (rz > maxZ) maxZ = rz;
    }
    targetBuffer[baseIndex + 0] = minX;
    targetBuffer[baseIndex + 1] = minY;
    targetBuffer[baseIndex + 2] = minZ;
    targetBuffer[baseIndex + 3] = maxX;
    targetBuffer[baseIndex + 4] = maxY;
    targetBuffer[baseIndex + 5] = maxZ;
    return targetBuffer;
  }
  computePrimitiveBounds(offset, count, targetBuffer) {
    const boundsOffset = targetBuffer.offset || 0;
    for (let i = offset, end = offset + count; i < end; i++) {
      this.writePrimitiveBounds(i, _tempBuffer, 0);
      const [lx, ly, lz, rx, ry, rz] = _tempBuffer;
      const cx = (lx + rx) / 2;
      const cy = (ly + ry) / 2;
      const cz = (lz + rz) / 2;
      const hx = (rx - lx) / 2;
      const hy = (ry - ly) / 2;
      const hz = (rz - lz) / 2;
      const baseIndex = (i - boundsOffset) * 6;
      targetBuffer[baseIndex + 0] = cx;
      targetBuffer[baseIndex + 1] = hx + (Math.abs(cx) + hx) * FLOAT32_EPSILON;
      targetBuffer[baseIndex + 2] = cy;
      targetBuffer[baseIndex + 3] = hy + (Math.abs(cy) + hy) * FLOAT32_EPSILON;
      targetBuffer[baseIndex + 4] = cz;
      targetBuffer[baseIndex + 5] = hz + (Math.abs(cz) + hz) * FLOAT32_EPSILON;
    }
    return targetBuffer;
  }
  /**
   * Adjusts all primitive offsets stored in the BVH leaf nodes by the given value. Useful when
   * geometry buffers have been shifted or compacted (e.g. when merging geometries).
   * @param {number} offset
   */
  shiftPrimitiveOffsets(offset) {
    const indirectBuffer = this._indirectBuffer;
    if (indirectBuffer) {
      for (let i = 0, l = indirectBuffer.length; i < l; i++) {
        indirectBuffer[i] += offset;
      }
    } else {
      const roots = this._roots;
      for (let rootIndex = 0; rootIndex < roots.length; rootIndex++) {
        const root = roots[rootIndex];
        const uint32Array = new Uint32Array(root);
        const uint16Array = new Uint16Array(root);
        const totalNodes = root.byteLength / BYTES_PER_NODE;
        for (let node = 0; node < totalNodes; node++) {
          const node32Index = UINT32_PER_NODE * node;
          const node16Index = 2 * node32Index;
          if (IS_LEAF(node16Index, uint16Array)) {
            uint32Array[node32Index + 6] += offset;
          }
        }
      }
    }
  }
  /**
   * Traverses all nodes of the BVH, invoking a callback for each node.
   *
   * For leaf nodes the callback receives `( depth, isLeaf, boundingData, offset, count )`.
   * For internal nodes it receives `( depth, isLeaf, boundingData, splitAxis )` and may
   * return `true` to stop descending into that node's children.
   *
   * @param {Function} callback
   * @param {number} [rootIndex=0]
   */
  traverse(callback, rootIndex = 0) {
    BVHTraversalHelper.setBVH(this, rootIndex);
    BVHTraversalHelper.traverse(callback);
    BVHTraversalHelper.reset();
  }
  /**
   * Refits all BVH node bounds to reflect the current primitive positions. Faster than
   * rebuilding the BVH but produces a less optimal tree after large vertex deformations.
   */
  refit() {
    const roots = this._roots;
    for (let rootIndex = 0, rootCount = roots.length; rootIndex < rootCount; rootIndex++) {
      const buffer = roots[rootIndex];
      const uint32Array = new Uint32Array(buffer);
      const uint16Array = new Uint16Array(buffer);
      const float32Array = new Float32Array(buffer);
      const totalNodes = buffer.byteLength / BYTES_PER_NODE;
      for (let nodeIndex = totalNodes - 1; nodeIndex >= 0; nodeIndex--) {
        const nodeIndex32 = nodeIndex * UINT32_PER_NODE;
        const nodeIndex16 = nodeIndex32 * 2;
        const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
        if (isLeaf) {
          const offset = OFFSET(nodeIndex32, uint32Array);
          const count = COUNT(nodeIndex16, uint16Array);
          this.writePrimitiveRangeBounds(offset, count, _tempBuffer, 0);
          float32Array.set(_tempBuffer, nodeIndex32);
        } else {
          const left = LEFT_NODE(nodeIndex32);
          const right = RIGHT_NODE(nodeIndex32, uint32Array);
          for (let i = 0; i < 3; i++) {
            const leftMin = float32Array[left + i];
            const leftMax = float32Array[left + i + 3];
            const rightMin = float32Array[right + i];
            const rightMax = float32Array[right + i + 3];
            float32Array[nodeIndex32 + i] = leftMin < rightMin ? leftMin : rightMin;
            float32Array[nodeIndex32 + i + 3] = leftMax > rightMax ? leftMax : rightMax;
          }
        }
      }
    }
  }
  /**
   * Computes the axis-aligned bounding box of all primitives in the BVH.
   * @param {Box3} target - Target box to write the result into.
   * @returns {Box3}
   */
  getBoundingBox(target) {
    target.makeEmpty();
    const roots = this._roots;
    roots.forEach((buffer) => {
      arrayToBox(0, new Float32Array(buffer), _tempBox);
      target.union(_tempBox);
    });
    return target;
  }
  /**
   * A generalized traversal function for performing spatial queries against the BVH. Returns
   * `true` as soon as a primitive has been reported as intersected. The tree is traversed
   * depth-first; `boundsTraverseOrder` controls which child is visited first. Returning
   * `CONTAINED` from `intersectsBounds` skips further child traversal and intersects all
   * primitives in that subtree immediately.
   *
   * @param {Object} callbacks
   * @param {IntersectsBoundsCallback} callbacks.intersectsBounds
   * @param {IntersectsRangeCallback} [callbacks.intersectsRange]
   * @param {BoundsTraverseOrderCallback} [callbacks.boundsTraverseOrder]
   * @returns {boolean}
   */
  // TODO: see if we can get rid of "iterateFunc" here as well as the primitive so the function
  // API aligns with the "shapecast" implementation
  shapecast(callbacks) {
    let {
      boundsTraverseOrder,
      intersectsBounds,
      intersectsRange,
      intersectsPrimitive,
      scratchPrimitive,
      iterate
    } = callbacks;
    if (intersectsRange && intersectsPrimitive) {
      const originalIntersectsRange = intersectsRange;
      intersectsRange = (offset, count, contained, depth, nodeIndex) => {
        if (!originalIntersectsRange(offset, count, contained, depth, nodeIndex)) {
          return iterate(offset, count, this, intersectsPrimitive, contained, depth, scratchPrimitive);
        }
        return true;
      };
    } else if (!intersectsRange) {
      if (intersectsPrimitive) {
        intersectsRange = (offset, count, contained, depth) => {
          return iterate(offset, count, this, intersectsPrimitive, contained, depth, scratchPrimitive);
        };
      } else {
        intersectsRange = (offset, count, contained) => {
          return contained;
        };
      }
    }
    let result = false;
    let nodeOffset = 0;
    const roots = this._roots;
    for (let i = 0, l = roots.length; i < l; i++) {
      const root = roots[i];
      result = shapecast(this, i, intersectsBounds, intersectsRange, boundsTraverseOrder, nodeOffset);
      if (result) {
        break;
      }
      nodeOffset += root.byteLength / BYTES_PER_NODE;
    }
    return result;
  }
  /**
   * Simultaneously traverses two BVH structures to find intersecting primitive pairs. Returns
   * `true` as soon as any intersection is reported. Both trees are traversed depth-first with
   * alternating descent. `matrixToLocal` transforms `otherBvh` into the local space of this BVH.
   *
   * @param {BVH} otherBvh
   * @param {Matrix4} matrixToLocal
   * @param {Object} callbacks
   * @param {IntersectsRangesCallback} callbacks.intersectsRanges
   * @returns {boolean}
   */
  bvhcast(otherBvh, matrixToLocal, callbacks) {
    let { intersectsRanges } = callbacks;
    return bvhcast(this, otherBvh, matrixToLocal, intersectsRanges);
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/GeometryBVH.js
import { Box3 as Box34 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/BufferUtils.js
function isSharedArrayBufferSupported() {
  return typeof SharedArrayBuffer !== "undefined";
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/build/geometryUtils.js
import { BufferAttribute } from "three";
function getVertexCount(geo) {
  return geo.index ? geo.index.count : geo.attributes.position.count;
}
function getTriCount(geo) {
  return getVertexCount(geo) / 3;
}
function getIndexArray(vertexCount, BufferConstructor = ArrayBuffer) {
  if (vertexCount > 65535) {
    return new Uint32Array(new BufferConstructor(4 * vertexCount));
  } else {
    return new Uint16Array(new BufferConstructor(2 * vertexCount));
  }
}
function ensureIndex(geo, options) {
  if (!geo.index) {
    const vertexCount = geo.attributes.position.count;
    const BufferConstructor = options.useSharedArrayBuffer ? SharedArrayBuffer : ArrayBuffer;
    const index = getIndexArray(vertexCount, BufferConstructor);
    geo.setIndex(new BufferAttribute(index, 1));
    for (let i = 0; i < vertexCount; i++) {
      index[i] = i;
    }
  }
}
function getFullPrimitiveRange(geo, range, stride) {
  const primitiveCount = getVertexCount(geo) / stride;
  const drawRange = range ? range : geo.drawRange;
  const start = drawRange.start / stride;
  const end = (drawRange.start + drawRange.count) / stride;
  const offset = Math.max(0, start);
  const count = Math.min(primitiveCount, end) - offset;
  return {
    offset: Math.floor(offset),
    count: Math.floor(count)
  };
}
function getPrimitiveGroupRanges(geo, stride) {
  return geo.groups.map((group) => ({
    offset: group.start / stride,
    count: group.count / stride
  }));
}
function getRootPrimitiveRanges(geo, range, stride) {
  const drawRange = getFullPrimitiveRange(geo, range, stride);
  const primitiveRanges = getPrimitiveGroupRanges(geo, stride);
  if (!primitiveRanges.length) {
    return [drawRange];
  }
  const ranges = [];
  const drawRangeStart = drawRange.offset;
  const drawRangeEnd = drawRange.offset + drawRange.count;
  const primitiveCount = getVertexCount(geo) / stride;
  const events = [];
  for (const group of primitiveRanges) {
    const { offset, count } = group;
    const groupStart = offset;
    const groupCount = isFinite(count) ? count : primitiveCount - offset;
    const groupEnd = offset + groupCount;
    if (groupStart < drawRangeEnd && groupEnd > drawRangeStart) {
      events.push({ pos: Math.max(drawRangeStart, groupStart), isStart: true });
      events.push({ pos: Math.min(drawRangeEnd, groupEnd), isStart: false });
    }
  }
  events.sort((a, b) => {
    if (a.pos !== b.pos) {
      return a.pos - b.pos;
    } else {
      return a.type === "end" ? -1 : 1;
    }
  });
  let activeGroups = 0;
  let lastPos = null;
  for (const event of events) {
    const newPos = event.pos;
    if (activeGroups !== 0 && newPos !== lastPos) {
      ranges.push({
        offset: lastPos,
        count: newPos - lastPos
      });
    }
    activeGroups += event.isStart ? 1 : -1;
    lastPos = newPos;
  }
  return ranges;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/GeometryBVH.js
function generateIndirectBuffer(ranges, useSharedArrayBuffer) {
  const lastRange = ranges[ranges.length - 1];
  const useUint32 = lastRange.offset + lastRange.count > 2 ** 16;
  const length = ranges.reduce((acc, val) => acc + val.count, 0);
  const byteCount = useUint32 ? 4 : 2;
  const buffer = useSharedArrayBuffer ? new SharedArrayBuffer(length * byteCount) : new ArrayBuffer(length * byteCount);
  const indirectBuffer = useUint32 ? new Uint32Array(buffer) : new Uint16Array(buffer);
  let index = 0;
  for (let r = 0; r < ranges.length; r++) {
    const { offset, count } = ranges[r];
    for (let i = 0; i < count; i++) {
      indirectBuffer[index + i] = offset + i;
    }
    index += count;
  }
  return indirectBuffer;
}
var GeometryBVH = class extends BVH {
  /**
   * Whether the BVH was built in indirect mode.
   * @type {boolean}
   * @readonly
   */
  get indirect() {
    return !!this._indirectBuffer;
  }
  get primitiveStride() {
    return null;
  }
  get primitiveBufferStride() {
    return this.indirect ? 1 : this.primitiveStride;
  }
  set primitiveBufferStride(v) {
  }
  get primitiveBuffer() {
    return this.indirect ? this._indirectBuffer : this.geometry.index.array;
  }
  set primitiveBuffer(v) {
  }
  constructor(geometry, options = {}) {
    if (!geometry.isBufferGeometry) {
      throw new Error("BVH: Only BufferGeometries are supported.");
    } else if (geometry.index && geometry.index.isInterleavedBufferAttribute) {
      throw new Error("BVH: InterleavedBufferAttribute is not supported for the index attribute.");
    }
    if (options.useSharedArrayBuffer && !isSharedArrayBufferSupported()) {
      throw new Error("BVH: SharedArrayBuffer is not available.");
    }
    super();
    this.geometry = geometry;
    this.resolvePrimitiveIndex = options.indirect ? (i) => this._indirectBuffer[i] : (i) => i;
    this.primitiveBuffer = null;
    this.primitiveBufferStride = null;
    this._indirectBuffer = null;
    options = {
      ...DEFAULT_OPTIONS,
      ...options
    };
    if (!options[SKIP_GENERATION]) {
      this.init(options);
    }
  }
  init(options) {
    const { geometry, primitiveStride } = this;
    if (options.indirect) {
      const ranges = getRootPrimitiveRanges(geometry, options.range, primitiveStride);
      const indirectBuffer = generateIndirectBuffer(ranges, options.useSharedArrayBuffer);
      this._indirectBuffer = indirectBuffer;
    } else {
      ensureIndex(geometry, options);
    }
    super.init(options);
    if (!geometry.boundingBox && options.setBoundingBox) {
      geometry.boundingBox = this.getBoundingBox(new Box34());
    }
  }
  // Abstract methods to be implemented by subclasses
  getRootRanges(range) {
    if (this.indirect) {
      return [{ offset: 0, count: this._indirectBuffer.length }];
    } else {
      return getRootPrimitiveRanges(this.geometry, range, this.primitiveStride);
    }
  }
  raycastObject3D() {
    throw new Error("BVH: raycastObject3D() not implemented");
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/MeshBVH.js
import { BufferAttribute as BufferAttribute2, FrontSide, Ray, Vector3 as Vector310, Matrix4 as Matrix47 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/OrientedBox.js
import { Vector3 as Vector34, Matrix4 as Matrix42, Line3 as Line33 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/SeparatingAxisBounds.js
import { Vector3 } from "three";
var SeparatingAxisBounds = class {
  constructor() {
    this.min = Infinity;
    this.max = -Infinity;
  }
  setFromPointsField(points, field) {
    let min = Infinity;
    let max = -Infinity;
    for (let i = 0, l = points.length; i < l; i++) {
      const p = points[i];
      const val = p[field];
      min = val < min ? val : min;
      max = val > max ? val : max;
    }
    this.min = min;
    this.max = max;
  }
  setFromPoints(axis, points) {
    let min = Infinity;
    let max = -Infinity;
    for (let i = 0, l = points.length; i < l; i++) {
      const p = points[i];
      const val = axis.dot(p);
      min = val < min ? val : min;
      max = val > max ? val : max;
    }
    this.min = min;
    this.max = max;
  }
  isSeparated(other) {
    return this.min > other.max || other.min > this.max;
  }
};
SeparatingAxisBounds.prototype.setFromBox = /* @__PURE__ */ (function() {
  const p = /* @__PURE__ */ new Vector3();
  return function setFromBox(axis, box) {
    const boxMin = box.min;
    const boxMax = box.max;
    let min = Infinity;
    let max = -Infinity;
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          p.x = boxMin.x * x + boxMax.x * (1 - x);
          p.y = boxMin.y * y + boxMax.y * (1 - y);
          p.z = boxMin.z * z + boxMax.z * (1 - z);
          const val = axis.dot(p);
          min = Math.min(val, min);
          max = Math.max(val, max);
        }
      }
    }
    this.min = min;
    this.max = max;
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/ExtendedTriangle.js
import { Triangle, Vector3 as Vector33, Vector2 as Vector22, Line3 as Line32, Plane as Plane2 } from "three";

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/MathUtilities.js
import { Vector3 as Vector32, Vector2, Plane, Line3 } from "three";
var closestPointLineToLine = /* @__PURE__ */ (function() {
  const dir1 = /* @__PURE__ */ new Vector32();
  const dir2 = /* @__PURE__ */ new Vector32();
  const v02 = /* @__PURE__ */ new Vector32();
  return function closestPointLineToLine2(l1, l2, result) {
    const v0 = l1.start;
    const v10 = dir1;
    const v2 = l2.start;
    const v32 = dir2;
    v02.subVectors(v0, v2);
    dir1.subVectors(l1.end, l1.start);
    dir2.subVectors(l2.end, l2.start);
    const d0232 = v02.dot(v32);
    const d3210 = v32.dot(v10);
    const d3232 = v32.dot(v32);
    const d0210 = v02.dot(v10);
    const d1010 = v10.dot(v10);
    const denom = d1010 * d3232 - d3210 * d3210;
    let d, d2;
    if (denom !== 0) {
      d = (d0232 * d3210 - d0210 * d3232) / denom;
    } else {
      d = 0;
    }
    d2 = (d0232 + d * d3210) / d3232;
    result.x = d;
    result.y = d2;
  };
})();
var closestPointsSegmentToSegment = /* @__PURE__ */ (function() {
  const paramResult = /* @__PURE__ */ new Vector2();
  const temp14 = /* @__PURE__ */ new Vector32();
  const temp23 = /* @__PURE__ */ new Vector32();
  return function closestPointsSegmentToSegment2(l1, l2, target1, target2) {
    closestPointLineToLine(l1, l2, paramResult);
    let d = paramResult.x;
    let d2 = paramResult.y;
    if (d >= 0 && d <= 1 && d2 >= 0 && d2 <= 1) {
      l1.at(d, target1);
      l2.at(d2, target2);
      return;
    } else if (d >= 0 && d <= 1) {
      if (d2 < 0) {
        l2.at(0, target2);
      } else {
        l2.at(1, target2);
      }
      l1.closestPointToPoint(target2, true, target1);
      return;
    } else if (d2 >= 0 && d2 <= 1) {
      if (d < 0) {
        l1.at(0, target1);
      } else {
        l1.at(1, target1);
      }
      l2.closestPointToPoint(target1, true, target2);
      return;
    } else {
      let p;
      if (d < 0) {
        p = l1.start;
      } else {
        p = l1.end;
      }
      let p2;
      if (d2 < 0) {
        p2 = l2.start;
      } else {
        p2 = l2.end;
      }
      const closestPoint = temp14;
      const closestPoint2 = temp23;
      l1.closestPointToPoint(p2, true, temp14);
      l2.closestPointToPoint(p, true, temp23);
      if (closestPoint.distanceToSquared(p2) <= closestPoint2.distanceToSquared(p)) {
        target1.copy(closestPoint);
        target2.copy(p2);
        return;
      } else {
        target1.copy(p);
        target2.copy(closestPoint2);
        return;
      }
    }
  };
})();
var sphereIntersectTriangle = /* @__PURE__ */ (function() {
  const closestPointTemp = /* @__PURE__ */ new Vector32();
  const projectedPointTemp = /* @__PURE__ */ new Vector32();
  const planeTemp = /* @__PURE__ */ new Plane();
  const lineTemp = /* @__PURE__ */ new Line3();
  return function sphereIntersectTriangle2(sphere, triangle4) {
    const { radius, center } = sphere;
    const { a, b, c } = triangle4;
    lineTemp.start = a;
    lineTemp.end = b;
    const closestPoint1 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint1.distanceTo(center) <= radius) return true;
    lineTemp.start = a;
    lineTemp.end = c;
    const closestPoint2 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint2.distanceTo(center) <= radius) return true;
    lineTemp.start = b;
    lineTemp.end = c;
    const closestPoint3 = lineTemp.closestPointToPoint(center, true, closestPointTemp);
    if (closestPoint3.distanceTo(center) <= radius) return true;
    const plane = triangle4.getPlane(planeTemp);
    const dp = Math.abs(plane.distanceToPoint(center));
    if (dp <= radius) {
      const pp = plane.projectPoint(center, projectedPointTemp);
      const cp = triangle4.containsPoint(pp);
      if (cp) return true;
    }
    return false;
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/ExtendedTriangle.js
var componentKeys = ["x", "y", "z"];
var ZERO_EPSILON = 1e-15;
var ZERO_EPSILON_SQR = ZERO_EPSILON * ZERO_EPSILON;
function isNearZero(value) {
  return Math.abs(value) < ZERO_EPSILON;
}
var ExtendedTriangle = class extends Triangle {
  constructor(...args) {
    super(...args);
    this.isExtendedTriangle = true;
    this.satAxes = new Array(4).fill().map(() => new Vector33());
    this.satBounds = new Array(4).fill().map(() => new SeparatingAxisBounds());
    this.points = [this.a, this.b, this.c];
    this.plane = new Plane2();
    this.isDegenerateIntoSegment = false;
    this.isDegenerateIntoPoint = false;
    this.degenerateSegment = new Line32();
    this.needsUpdate = true;
  }
  /**
   * Returns whether the triangle intersects the given sphere.
   * @param {Sphere} sphere
   * @returns {boolean}
   */
  intersectsSphere(sphere) {
    return sphereIntersectTriangle(sphere, this);
  }
  update() {
    const a = this.a;
    const b = this.b;
    const c = this.c;
    const points = this.points;
    const satAxes = this.satAxes;
    const satBounds = this.satBounds;
    const axis0 = satAxes[0];
    const sab0 = satBounds[0];
    this.getNormal(axis0);
    sab0.setFromPoints(axis0, points);
    const axis1 = satAxes[1];
    const sab1 = satBounds[1];
    axis1.subVectors(a, b);
    sab1.setFromPoints(axis1, points);
    const axis2 = satAxes[2];
    const sab2 = satBounds[2];
    axis2.subVectors(b, c);
    sab2.setFromPoints(axis2, points);
    const axis3 = satAxes[3];
    const sab3 = satBounds[3];
    axis3.subVectors(c, a);
    sab3.setFromPoints(axis3, points);
    const lengthAB = axis1.length();
    const lengthBC = axis2.length();
    const lengthCA = axis3.length();
    this.isDegenerateIntoPoint = false;
    this.isDegenerateIntoSegment = false;
    if (lengthAB < ZERO_EPSILON) {
      if (lengthBC < ZERO_EPSILON || lengthCA < ZERO_EPSILON) {
        this.isDegenerateIntoPoint = true;
      } else {
        this.isDegenerateIntoSegment = true;
        this.degenerateSegment.start.copy(a);
        this.degenerateSegment.end.copy(c);
      }
    } else if (lengthBC < ZERO_EPSILON) {
      if (lengthCA < ZERO_EPSILON) {
        this.isDegenerateIntoPoint = true;
      } else {
        this.isDegenerateIntoSegment = true;
        this.degenerateSegment.start.copy(b);
        this.degenerateSegment.end.copy(a);
      }
    } else if (lengthCA < ZERO_EPSILON) {
      this.isDegenerateIntoSegment = true;
      this.degenerateSegment.start.copy(c);
      this.degenerateSegment.end.copy(b);
    }
    this.plane.setFromNormalAndCoplanarPoint(axis0, a);
    this.needsUpdate = false;
  }
};
ExtendedTriangle.prototype.closestPointToSegment = /* @__PURE__ */ (function() {
  const point1 = /* @__PURE__ */ new Vector33();
  const point2 = /* @__PURE__ */ new Vector33();
  const edge = /* @__PURE__ */ new Line32();
  return function distanceToSegment(segment, target1 = null, target2 = null) {
    if (this.needsUpdate) {
      this.update();
    }
    const { start, end } = segment;
    const points = this.points;
    let distSq;
    let closestDistanceSq = Infinity;
    const startDist = this.plane.distanceToPoint(start);
    const endDist = this.plane.distanceToPoint(end);
    if (startDist * endDist < 0 && this.plane.intersectLine(segment, point1) !== null && this.containsPoint(point1)) {
      if (target1) target1.copy(point1);
      if (target2) target2.copy(point1);
      return 0;
    }
    for (let i = 0; i < 3; i++) {
      const nexti = (i + 1) % 3;
      edge.start.copy(points[i]);
      edge.end.copy(points[nexti]);
      closestPointsSegmentToSegment(edge, segment, point1, point2);
      distSq = point1.distanceToSquared(point2);
      if (distSq < closestDistanceSq) {
        closestDistanceSq = distSq;
        if (target1) target1.copy(point1);
        if (target2) target2.copy(point2);
      }
    }
    this.closestPointToPoint(start, point1);
    distSq = start.distanceToSquared(point1);
    if (distSq < closestDistanceSq) {
      closestDistanceSq = distSq;
      if (target1) target1.copy(point1);
      if (target2) target2.copy(start);
    }
    this.closestPointToPoint(end, point1);
    distSq = end.distanceToSquared(point1);
    if (distSq < closestDistanceSq) {
      closestDistanceSq = distSq;
      if (target1) target1.copy(point1);
      if (target2) target2.copy(end);
    }
    return Math.sqrt(closestDistanceSq);
  };
})();
ExtendedTriangle.prototype.intersectsTriangle = /* @__PURE__ */ (function() {
  const saTri2 = /* @__PURE__ */ new ExtendedTriangle();
  const cachedSatBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedSatBounds2 = /* @__PURE__ */ new SeparatingAxisBounds();
  const tmpVec = /* @__PURE__ */ new Vector33();
  const dir1 = /* @__PURE__ */ new Vector33();
  const dir2 = /* @__PURE__ */ new Vector33();
  const tempDir = /* @__PURE__ */ new Vector33();
  const edge1 = /* @__PURE__ */ new Line32();
  const edge2 = /* @__PURE__ */ new Line32();
  const tempPoint = /* @__PURE__ */ new Vector33();
  const bounds1 = /* @__PURE__ */ new Vector22();
  const bounds2 = /* @__PURE__ */ new Vector22();
  function coplanarIntersectsTriangle(self, other, target, suppressLog) {
    const planeNormal = tmpVec;
    if (!self.isDegenerateIntoPoint && !self.isDegenerateIntoSegment) {
      planeNormal.copy(self.plane.normal);
    } else {
      planeNormal.copy(other.plane.normal);
    }
    const satBounds1 = self.satBounds;
    const satAxes1 = self.satAxes;
    for (let i = 1; i < 4; i++) {
      const sb = satBounds1[i];
      const sa = satAxes1[i];
      cachedSatBounds.setFromPoints(sa, other.points);
      if (sb.isSeparated(cachedSatBounds)) return false;
      tempDir.copy(planeNormal).cross(sa);
      cachedSatBounds.setFromPoints(tempDir, self.points);
      cachedSatBounds2.setFromPoints(tempDir, other.points);
      if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
    }
    const satBounds2 = other.satBounds;
    const satAxes2 = other.satAxes;
    for (let i = 1; i < 4; i++) {
      const sb = satBounds2[i];
      const sa = satAxes2[i];
      cachedSatBounds.setFromPoints(sa, self.points);
      if (sb.isSeparated(cachedSatBounds)) return false;
      tempDir.crossVectors(planeNormal, sa);
      cachedSatBounds.setFromPoints(tempDir, self.points);
      cachedSatBounds2.setFromPoints(tempDir, other.points);
      if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
    }
    if (target) {
      if (!suppressLog) {
        console.warn("ExtendedTriangle.intersectsTriangle: Triangles are coplanar which does not support an output edge. Setting edge to 0, 0, 0.");
      }
      target.start.set(0, 0, 0);
      target.end.set(0, 0, 0);
    }
    return true;
  }
  function findSingleBounds(a, b, c, aProj, bProj, cProj, aDist, bDist, cDist, bounds, edge) {
    let t = aDist / (aDist - bDist);
    bounds.x = aProj + (bProj - aProj) * t;
    edge.start.subVectors(b, a).multiplyScalar(t).add(a);
    t = aDist / (aDist - cDist);
    bounds.y = aProj + (cProj - aProj) * t;
    edge.end.subVectors(c, a).multiplyScalar(t).add(a);
  }
  function findIntersectionLineBounds(self, aProj, bProj, cProj, abDist, acDist, aDist, bDist, cDist, bounds, edge) {
    if (abDist > 0) {
      findSingleBounds(self.c, self.a, self.b, cProj, aProj, bProj, cDist, aDist, bDist, bounds, edge);
    } else if (acDist > 0) {
      findSingleBounds(self.b, self.a, self.c, bProj, aProj, cProj, bDist, aDist, cDist, bounds, edge);
    } else if (bDist * cDist > 0 || aDist != 0) {
      findSingleBounds(self.a, self.b, self.c, aProj, bProj, cProj, aDist, bDist, cDist, bounds, edge);
    } else if (bDist != 0) {
      findSingleBounds(self.b, self.a, self.c, bProj, aProj, cProj, bDist, aDist, cDist, bounds, edge);
    } else if (cDist != 0) {
      findSingleBounds(self.c, self.a, self.b, cProj, aProj, bProj, cDist, aDist, bDist, bounds, edge);
    } else {
      return true;
    }
    return false;
  }
  function intersectTriangleSegment(triangle4, degenerateTriangle, target, suppressLog) {
    const segment = degenerateTriangle.degenerateSegment;
    const startDist = triangle4.plane.distanceToPoint(segment.start);
    const endDist = triangle4.plane.distanceToPoint(segment.end);
    if (isNearZero(startDist)) {
      if (isNearZero(endDist)) {
        return coplanarIntersectsTriangle(triangle4, degenerateTriangle, target, suppressLog);
      } else {
        if (target) {
          target.start.copy(segment.start);
          target.end.copy(segment.start);
        }
        return triangle4.containsPoint(segment.start);
      }
    } else if (isNearZero(endDist)) {
      if (target) {
        target.start.copy(segment.end);
        target.end.copy(segment.end);
      }
      return triangle4.containsPoint(segment.end);
    } else {
      if (triangle4.plane.intersectLine(segment, tmpVec) != null) {
        if (target) {
          target.start.copy(tmpVec);
          target.end.copy(tmpVec);
        }
        return triangle4.containsPoint(tmpVec);
      } else {
        return false;
      }
    }
  }
  function intersectTrianglePoint(triangle4, degenerateTriangle, target) {
    const point = degenerateTriangle.a;
    if (isNearZero(triangle4.plane.distanceToPoint(point)) && triangle4.containsPoint(point)) {
      if (target) {
        target.start.copy(point);
        target.end.copy(point);
      }
      return true;
    } else {
      return false;
    }
  }
  function intersectSegmentPoint(segmentTri, pointTri, target) {
    const segment = segmentTri.degenerateSegment;
    const point = pointTri.a;
    segment.closestPointToPoint(point, true, tmpVec);
    if (point.distanceToSquared(tmpVec) < ZERO_EPSILON_SQR) {
      if (target) {
        target.start.copy(point);
        target.end.copy(point);
      }
      return true;
    } else {
      return false;
    }
  }
  function handleDegenerateCases(self, other, target, suppressLog) {
    if (self.isDegenerateIntoSegment) {
      if (other.isDegenerateIntoSegment) {
        const segment1 = self.degenerateSegment;
        const segment2 = other.degenerateSegment;
        const delta1 = dir1;
        const delta2 = dir2;
        segment1.delta(delta1);
        segment2.delta(delta2);
        const startDelta = tmpVec.subVectors(segment2.start, segment1.start);
        const denom = delta1.x * delta2.y - delta1.y * delta2.x;
        if (isNearZero(denom)) {
          return false;
        }
        const t = (startDelta.x * delta2.y - startDelta.y * delta2.x) / denom;
        const u = -(delta1.x * startDelta.y - delta1.y * startDelta.x) / denom;
        if (t < 0 || t > 1 || u < 0 || u > 1) {
          return false;
        }
        const z1 = segment1.start.z + delta1.z * t;
        const z2 = segment2.start.z + delta2.z * u;
        if (isNearZero(z1 - z2)) {
          if (target) {
            target.start.copy(segment1.start).addScaledVector(delta1, t);
            target.end.copy(segment1.start).addScaledVector(delta1, t);
          }
          return true;
        } else {
          return false;
        }
      } else if (other.isDegenerateIntoPoint) {
        return intersectSegmentPoint(self, other, target);
      } else {
        return intersectTriangleSegment(other, self, target, suppressLog);
      }
    } else if (self.isDegenerateIntoPoint) {
      if (other.isDegenerateIntoPoint) {
        if (other.a.distanceToSquared(self.a) < ZERO_EPSILON_SQR) {
          if (target) {
            target.start.copy(self.a);
            target.end.copy(self.a);
          }
          return true;
        } else {
          return false;
        }
      } else if (other.isDegenerateIntoSegment) {
        return intersectSegmentPoint(other, self, target);
      } else {
        return intersectTrianglePoint(other, self, target);
      }
    } else {
      if (other.isDegenerateIntoPoint) {
        return intersectTrianglePoint(self, other, target);
      } else if (other.isDegenerateIntoSegment) {
        return intersectTriangleSegment(self, other, target, suppressLog);
      }
    }
  }
  return function intersectsTriangle(other, target = null, suppressLog = false) {
    if (this.needsUpdate) {
      this.update();
    }
    if (!other.isExtendedTriangle) {
      saTri2.copy(other);
      saTri2.update();
      other = saTri2;
    } else if (other.needsUpdate) {
      other.update();
    }
    const res = handleDegenerateCases(this, other, target, suppressLog);
    if (res !== void 0) {
      return res;
    }
    const plane1 = this.plane;
    const plane2 = other.plane;
    let a1Dist = plane2.distanceToPoint(this.a);
    let b1Dist = plane2.distanceToPoint(this.b);
    let c1Dist = plane2.distanceToPoint(this.c);
    if (isNearZero(a1Dist))
      a1Dist = 0;
    if (isNearZero(b1Dist))
      b1Dist = 0;
    if (isNearZero(c1Dist))
      c1Dist = 0;
    const a1b1Dist = a1Dist * b1Dist;
    const a1c1Dist = a1Dist * c1Dist;
    if (a1b1Dist > 0 && a1c1Dist > 0) {
      return false;
    }
    let a2Dist = plane1.distanceToPoint(other.a);
    let b2Dist = plane1.distanceToPoint(other.b);
    let c2Dist = plane1.distanceToPoint(other.c);
    if (isNearZero(a2Dist))
      a2Dist = 0;
    if (isNearZero(b2Dist))
      b2Dist = 0;
    if (isNearZero(c2Dist))
      c2Dist = 0;
    const a2b2Dist = a2Dist * b2Dist;
    const a2c2Dist = a2Dist * c2Dist;
    if (a2b2Dist > 0 && a2c2Dist > 0) {
      return false;
    }
    dir1.copy(plane1.normal);
    dir2.copy(plane2.normal);
    const intersectionLine = dir1.cross(dir2);
    let componentIndex = 0;
    let maxComponent = Math.abs(intersectionLine.x);
    const comp1 = Math.abs(intersectionLine.y);
    if (comp1 > maxComponent) {
      maxComponent = comp1;
      componentIndex = 1;
    }
    const comp2 = Math.abs(intersectionLine.z);
    if (comp2 > maxComponent) {
      componentIndex = 2;
    }
    const key = componentKeys[componentIndex];
    const a1Proj = this.a[key];
    const b1Proj = this.b[key];
    const c1Proj = this.c[key];
    const a2Proj = other.a[key];
    const b2Proj = other.b[key];
    const c2Proj = other.c[key];
    if (findIntersectionLineBounds(this, a1Proj, b1Proj, c1Proj, a1b1Dist, a1c1Dist, a1Dist, b1Dist, c1Dist, bounds1, edge1)) {
      return coplanarIntersectsTriangle(this, other, target, suppressLog);
    }
    if (findIntersectionLineBounds(other, a2Proj, b2Proj, c2Proj, a2b2Dist, a2c2Dist, a2Dist, b2Dist, c2Dist, bounds2, edge2)) {
      return coplanarIntersectsTriangle(this, other, target, suppressLog);
    }
    if (bounds1.y < bounds1.x) {
      const tmp = bounds1.y;
      bounds1.y = bounds1.x;
      bounds1.x = tmp;
      tempPoint.copy(edge1.start);
      edge1.start.copy(edge1.end);
      edge1.end.copy(tempPoint);
    }
    if (bounds2.y < bounds2.x) {
      const tmp = bounds2.y;
      bounds2.y = bounds2.x;
      bounds2.x = tmp;
      tempPoint.copy(edge2.start);
      edge2.start.copy(edge2.end);
      edge2.end.copy(tempPoint);
    }
    if (bounds1.y < bounds2.x || bounds2.y < bounds1.x) {
      return false;
    }
    if (target) {
      if (bounds2.x > bounds1.x) {
        target.start.copy(edge2.start);
      } else {
        target.start.copy(edge1.start);
      }
      if (bounds2.y < bounds1.y) {
        target.end.copy(edge2.end);
      } else {
        target.end.copy(edge1.end);
      }
    }
    return true;
  };
})();
ExtendedTriangle.prototype.distanceToPoint = /* @__PURE__ */ (function() {
  const target = /* @__PURE__ */ new Vector33();
  return function distanceToPoint(point) {
    this.closestPointToPoint(point, target);
    return point.distanceTo(target);
  };
})();
ExtendedTriangle.prototype.distanceToTriangle = /* @__PURE__ */ (function() {
  const point = /* @__PURE__ */ new Vector33();
  const point2 = /* @__PURE__ */ new Vector33();
  const cornerFields = ["a", "b", "c"];
  const line1 = /* @__PURE__ */ new Line32();
  const line2 = /* @__PURE__ */ new Line32();
  return function distanceToTriangle(other, target1 = null, target2 = null) {
    const lineTarget = target1 || target2 ? line1 : null;
    if (this.intersectsTriangle(other, lineTarget, true)) {
      if (target1 || target2) {
        if (target1) lineTarget.getCenter(target1);
        if (target2) lineTarget.getCenter(target2);
      }
      return 0;
    }
    let closestDistanceSq = Infinity;
    for (let i = 0; i < 3; i++) {
      let dist;
      const field = cornerFields[i];
      const otherVec = other[field];
      this.closestPointToPoint(otherVec, point);
      dist = otherVec.distanceToSquared(point);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(point);
        if (target2) target2.copy(otherVec);
      }
      const thisVec = this[field];
      other.closestPointToPoint(thisVec, point);
      dist = thisVec.distanceToSquared(point);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(thisVec);
        if (target2) target2.copy(point);
      }
    }
    for (let i = 0; i < 3; i++) {
      const f11 = cornerFields[i];
      const f12 = cornerFields[(i + 1) % 3];
      line1.set(this[f11], this[f12]);
      for (let i2 = 0; i2 < 3; i2++) {
        const f21 = cornerFields[i2];
        const f22 = cornerFields[(i2 + 1) % 3];
        line2.set(other[f21], other[f22]);
        closestPointsSegmentToSegment(line1, line2, point, point2);
        const dist = point.distanceToSquared(point2);
        if (dist < closestDistanceSq) {
          closestDistanceSq = dist;
          if (target1) target1.copy(point);
          if (target2) target2.copy(point2);
        }
      }
    }
    return Math.sqrt(closestDistanceSq);
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/math/OrientedBox.js
var OrientedBox = class {
  constructor(min, max, matrix) {
    this.isOrientedBox = true;
    this.min = new Vector34();
    this.max = new Vector34();
    this.matrix = new Matrix42();
    this.invMatrix = new Matrix42();
    this.points = new Array(8).fill().map(() => new Vector34());
    this.satAxes = new Array(3).fill().map(() => new Vector34());
    this.satBounds = new Array(3).fill().map(() => new SeparatingAxisBounds());
    this.alignedSatBounds = new Array(3).fill().map(() => new SeparatingAxisBounds());
    this.needsUpdate = false;
    if (min) this.min.copy(min);
    if (max) this.max.copy(max);
    if (matrix) this.matrix.copy(matrix);
  }
  /**
   * Sets the oriented box parameters.
   * @param {Vector3} min
   * @param {Vector3} max
   * @param {Matrix4} matrix
   */
  set(min, max, matrix) {
    this.min.copy(min);
    this.max.copy(max);
    this.matrix.copy(matrix);
    this.needsUpdate = true;
  }
  copy(other) {
    this.min.copy(other.min);
    this.max.copy(other.max);
    this.matrix.copy(other.matrix);
    this.needsUpdate = true;
  }
};
OrientedBox.prototype.update = /* @__PURE__ */ (function() {
  return function update() {
    const matrix = this.matrix;
    const min = this.min;
    const max = this.max;
    const points = this.points;
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          const i = (1 << 0) * x | (1 << 1) * y | (1 << 2) * z;
          const v = points[i];
          v.x = x ? max.x : min.x;
          v.y = y ? max.y : min.y;
          v.z = z ? max.z : min.z;
          v.applyMatrix4(matrix);
        }
      }
    }
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    const minVec = points[0];
    for (let i = 0; i < 3; i++) {
      const axis = satAxes[i];
      const sb = satBounds[i];
      const index = 1 << i;
      const pi = points[index];
      axis.subVectors(minVec, pi);
      sb.setFromPoints(axis, points);
    }
    const alignedSatBounds = this.alignedSatBounds;
    alignedSatBounds[0].setFromPointsField(points, "x");
    alignedSatBounds[1].setFromPointsField(points, "y");
    alignedSatBounds[2].setFromPointsField(points, "z");
    this.invMatrix.copy(this.matrix).invert();
    this.needsUpdate = false;
  };
})();
OrientedBox.prototype.intersectsBox = /* @__PURE__ */ (function() {
  const aabbBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  return function intersectsBox(box) {
    if (this.needsUpdate) {
      this.update();
    }
    const min = box.min;
    const max = box.max;
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    const alignedSatBounds = this.alignedSatBounds;
    aabbBounds.min = min.x;
    aabbBounds.max = max.x;
    if (alignedSatBounds[0].isSeparated(aabbBounds)) return false;
    aabbBounds.min = min.y;
    aabbBounds.max = max.y;
    if (alignedSatBounds[1].isSeparated(aabbBounds)) return false;
    aabbBounds.min = min.z;
    aabbBounds.max = max.z;
    if (alignedSatBounds[2].isSeparated(aabbBounds)) return false;
    for (let i = 0; i < 3; i++) {
      const axis = satAxes[i];
      const sb = satBounds[i];
      aabbBounds.setFromBox(axis, box);
      if (sb.isSeparated(aabbBounds)) return false;
    }
    return true;
  };
})();
OrientedBox.prototype.intersectsTriangle = /* @__PURE__ */ (function() {
  const saTri = /* @__PURE__ */ new ExtendedTriangle();
  const pointsArr = /* @__PURE__ */ new Array(3);
  const cachedSatBounds = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedSatBounds2 = /* @__PURE__ */ new SeparatingAxisBounds();
  const cachedAxis = /* @__PURE__ */ new Vector34();
  return function intersectsTriangle(triangle4) {
    if (this.needsUpdate) {
      this.update();
    }
    if (!triangle4.isExtendedTriangle) {
      saTri.copy(triangle4);
      saTri.update();
      triangle4 = saTri;
    } else if (triangle4.needsUpdate) {
      triangle4.update();
    }
    const satBounds = this.satBounds;
    const satAxes = this.satAxes;
    pointsArr[0] = triangle4.a;
    pointsArr[1] = triangle4.b;
    pointsArr[2] = triangle4.c;
    for (let i = 0; i < 3; i++) {
      const sb = satBounds[i];
      const sa = satAxes[i];
      cachedSatBounds.setFromPoints(sa, pointsArr);
      if (sb.isSeparated(cachedSatBounds)) return false;
    }
    const triSatBounds = triangle4.satBounds;
    const triSatAxes = triangle4.satAxes;
    const points = this.points;
    for (let i = 0; i < 3; i++) {
      const sb = triSatBounds[i];
      const sa = triSatAxes[i];
      cachedSatBounds.setFromPoints(sa, points);
      if (sb.isSeparated(cachedSatBounds)) return false;
    }
    for (let i = 0; i < 3; i++) {
      const sa1 = satAxes[i];
      for (let i2 = 0; i2 < 4; i2++) {
        const sa2 = triSatAxes[i2];
        cachedAxis.crossVectors(sa1, sa2);
        cachedSatBounds.setFromPoints(cachedAxis, pointsArr);
        cachedSatBounds2.setFromPoints(cachedAxis, points);
        if (cachedSatBounds.isSeparated(cachedSatBounds2)) return false;
      }
    }
    return true;
  };
})();
OrientedBox.prototype.closestPointToPoint = /* @__PURE__ */ (function() {
  return function closestPointToPoint2(point, target1) {
    if (this.needsUpdate) {
      this.update();
    }
    target1.copy(point).applyMatrix4(this.invMatrix).clamp(this.min, this.max).applyMatrix4(this.matrix);
    return target1;
  };
})();
OrientedBox.prototype.distanceToPoint = (function() {
  const target = new Vector34();
  return function distanceToPoint(point) {
    this.closestPointToPoint(point, target);
    return point.distanceTo(target);
  };
})();
OrientedBox.prototype.distanceToBox = /* @__PURE__ */ (function() {
  const xyzFields = ["x", "y", "z"];
  const segments1 = /* @__PURE__ */ new Array(12).fill().map(() => new Line33());
  const segments2 = /* @__PURE__ */ new Array(12).fill().map(() => new Line33());
  const point1 = /* @__PURE__ */ new Vector34();
  const point2 = /* @__PURE__ */ new Vector34();
  return function distanceToBox(box, threshold = 0, target1 = null, target2 = null) {
    if (this.needsUpdate) {
      this.update();
    }
    if (this.intersectsBox(box)) {
      if (target1 || target2) {
        box.getCenter(point2);
        this.closestPointToPoint(point2, point1);
        box.closestPointToPoint(point1, point2);
        if (target1) target1.copy(point1);
        if (target2) target2.copy(point2);
      }
      return 0;
    }
    const threshold2 = threshold * threshold;
    const min = box.min;
    const max = box.max;
    const points = this.points;
    let closestDistanceSq = Infinity;
    for (let i = 0; i < 8; i++) {
      const p = points[i];
      point2.copy(p).clamp(min, max);
      const dist = p.distanceToSquared(point2);
      if (dist < closestDistanceSq) {
        closestDistanceSq = dist;
        if (target1) target1.copy(p);
        if (target2) target2.copy(point2);
        if (dist < threshold2) return Math.sqrt(dist);
      }
    }
    let count = 0;
    for (let i = 0; i < 3; i++) {
      for (let i1 = 0; i1 <= 1; i1++) {
        for (let i2 = 0; i2 <= 1; i2++) {
          const nextIndex = (i + 1) % 3;
          const nextIndex2 = (i + 2) % 3;
          const index = i1 << nextIndex | i2 << nextIndex2;
          const index2 = 1 << i | i1 << nextIndex | i2 << nextIndex2;
          const p1 = points[index];
          const p2 = points[index2];
          const line1 = segments1[count];
          line1.set(p1, p2);
          const f1 = xyzFields[i];
          const f2 = xyzFields[nextIndex];
          const f3 = xyzFields[nextIndex2];
          const line2 = segments2[count];
          const start = line2.start;
          const end = line2.end;
          start[f1] = min[f1];
          start[f2] = i1 ? min[f2] : max[f2];
          start[f3] = i2 ? min[f3] : max[f3];
          end[f1] = max[f1];
          end[f2] = i1 ? min[f2] : max[f2];
          end[f3] = i2 ? min[f3] : max[f3];
          count++;
        }
      }
    }
    for (let x = 0; x <= 1; x++) {
      for (let y = 0; y <= 1; y++) {
        for (let z = 0; z <= 1; z++) {
          point2.x = x ? max.x : min.x;
          point2.y = y ? max.y : min.y;
          point2.z = z ? max.z : min.z;
          this.closestPointToPoint(point2, point1);
          const dist = point2.distanceToSquared(point1);
          if (dist < closestDistanceSq) {
            closestDistanceSq = dist;
            if (target1) target1.copy(point1);
            if (target2) target2.copy(point2);
            if (dist < threshold2) return Math.sqrt(dist);
          }
        }
      }
    }
    for (let i = 0; i < 12; i++) {
      const l1 = segments1[i];
      for (let i2 = 0; i2 < 12; i2++) {
        const l2 = segments2[i2];
        closestPointsSegmentToSegment(l1, l2, point1, point2);
        const dist = point1.distanceToSquared(point2);
        if (dist < closestDistanceSq) {
          closestDistanceSq = dist;
          if (target1) target1.copy(point1);
          if (target2) target2.copy(point2);
          if (dist < threshold2) return Math.sqrt(dist);
        }
      }
    }
    return Math.sqrt(closestDistanceSq);
  };
})();

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ExtendedTrianglePool.js
var ExtendedTrianglePoolBase = class extends PrimitivePool {
  constructor() {
    super(() => new ExtendedTriangle());
  }
};
var ExtendedTrianglePool = /* @__PURE__ */ new ExtendedTrianglePoolBase();

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToPoint.js
import { Vector3 as Vector35 } from "three";
var temp = /* @__PURE__ */ new Vector35();
var temp1 = /* @__PURE__ */ new Vector35();
function closestPointToPoint(bvh, point, target = {}, minThreshold = 0, maxThreshold = Infinity) {
  const minThresholdSq = minThreshold * minThreshold;
  const maxThresholdSq = maxThreshold * maxThreshold;
  let closestDistanceSq = Infinity;
  let closestDistanceTriIndex = null;
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        temp.copy(point).clamp(box.min, box.max);
        return temp.distanceToSquared(point);
      },
      intersectsBounds: (box, isLeaf, score) => {
        return score < closestDistanceSq && score < maxThresholdSq;
      },
      intersectsTriangle: (tri, triIndex) => {
        tri.closestPointToPoint(point, temp);
        const distSq = point.distanceToSquared(temp);
        if (distSq < closestDistanceSq) {
          temp1.copy(temp);
          closestDistanceSq = distSq;
          closestDistanceTriIndex = triIndex;
        }
        if (distSq < minThresholdSq) {
          return true;
        } else {
          return false;
        }
      }
    }
  );
  if (closestDistanceSq === Infinity) return null;
  const closestDistance = Math.sqrt(closestDistanceSq);
  if (!target.point) target.point = temp1.clone();
  else target.point.copy(temp1);
  target.distance = closestDistance, target.faceIndex = closestDistanceTriIndex;
  return target;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ThreeRayIntersectUtilities.js
import { Vector3 as Vector36, Vector2 as Vector23, Triangle as Triangle2, DoubleSide, BackSide, REVISION } from "three";
var IS_GT_REVISION_169 = parseInt(REVISION) >= 169;
var IS_LT_REVISION_161 = parseInt(REVISION) <= 161;
var _vA = /* @__PURE__ */ new Vector36();
var _vB = /* @__PURE__ */ new Vector36();
var _vC = /* @__PURE__ */ new Vector36();
var _uvA = /* @__PURE__ */ new Vector23();
var _uvB = /* @__PURE__ */ new Vector23();
var _uvC = /* @__PURE__ */ new Vector23();
var _normalA = /* @__PURE__ */ new Vector36();
var _normalB = /* @__PURE__ */ new Vector36();
var _normalC = /* @__PURE__ */ new Vector36();
var _intersectionPoint = /* @__PURE__ */ new Vector36();
function checkIntersection(ray, pA, pB, pC, point, side, near, far) {
  let intersect;
  if (side === BackSide) {
    intersect = ray.intersectTriangle(pC, pB, pA, true, point);
  } else {
    intersect = ray.intersectTriangle(pA, pB, pC, side !== DoubleSide, point);
  }
  if (intersect === null) return null;
  const distance = ray.origin.distanceTo(point);
  if (distance < near || distance > far) return null;
  return {
    distance,
    point: point.clone()
  };
}
function checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far) {
  _vA.fromBufferAttribute(position, a);
  _vB.fromBufferAttribute(position, b);
  _vC.fromBufferAttribute(position, c);
  const intersection = checkIntersection(ray, _vA, _vB, _vC, _intersectionPoint, side, near, far);
  if (intersection) {
    if (uv) {
      _uvA.fromBufferAttribute(uv, a);
      _uvB.fromBufferAttribute(uv, b);
      _uvC.fromBufferAttribute(uv, c);
      intersection.uv = new Vector23();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _uvA, _uvB, _uvC, intersection.uv);
      if (!IS_GT_REVISION_169) {
        intersection.uv = res;
      }
    }
    if (uv1) {
      _uvA.fromBufferAttribute(uv1, a);
      _uvB.fromBufferAttribute(uv1, b);
      _uvC.fromBufferAttribute(uv1, c);
      intersection.uv1 = new Vector23();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _uvA, _uvB, _uvC, intersection.uv1);
      if (!IS_GT_REVISION_169) {
        intersection.uv1 = res;
      }
      if (IS_LT_REVISION_161) {
        intersection.uv2 = intersection.uv1;
      }
    }
    if (normal) {
      _normalA.fromBufferAttribute(normal, a);
      _normalB.fromBufferAttribute(normal, b);
      _normalC.fromBufferAttribute(normal, c);
      intersection.normal = new Vector36();
      const res = Triangle2.getInterpolation(_intersectionPoint, _vA, _vB, _vC, _normalA, _normalB, _normalC, intersection.normal);
      if (intersection.normal.dot(ray.direction) > 0) {
        intersection.normal.multiplyScalar(-1);
      }
      if (!IS_GT_REVISION_169) {
        intersection.normal = res;
      }
    }
    const face = {
      a,
      b,
      c,
      normal: new Vector36(),
      materialIndex: 0
    };
    Triangle2.getNormal(_vA, _vB, _vC, face.normal);
    intersection.face = face;
    intersection.faceIndex = a;
    if (IS_GT_REVISION_169) {
      const barycoord = new Vector36();
      Triangle2.getBarycoord(_intersectionPoint, _vA, _vB, _vC, barycoord);
      intersection.barycoord = barycoord;
    }
  }
  return intersection;
}
function getSide(materialOrSide) {
  return materialOrSide && materialOrSide.isMaterial ? materialOrSide.side : materialOrSide;
}
function intersectTri(geometry, materialOrSide, ray, tri, intersections, near, far) {
  const triOffset = tri * 3;
  let a = triOffset + 0;
  let b = triOffset + 1;
  let c = triOffset + 2;
  const { index, groups } = geometry;
  if (geometry.index) {
    a = index.getX(a);
    b = index.getX(b);
    c = index.getX(c);
  }
  const { position, normal, uv, uv1 } = geometry.attributes;
  if (Array.isArray(materialOrSide)) {
    const firstIndex = tri * 3;
    for (let i = 0, l = groups.length; i < l; i++) {
      const { start, count, materialIndex } = groups[i];
      if (firstIndex >= start && firstIndex < start + count) {
        const side = getSide(materialOrSide[materialIndex]);
        const intersection = checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far);
        if (intersection) {
          intersection.faceIndex = tri;
          intersection.face.materialIndex = materialIndex;
          if (intersections) {
            intersections.push(intersection);
          } else {
            return intersection;
          }
        }
      }
    }
  } else {
    const side = getSide(materialOrSide);
    const intersection = checkBufferGeometryIntersection(ray, position, normal, uv, uv1, a, b, c, side, near, far);
    if (intersection) {
      intersection.faceIndex = tri;
      intersection.face.materialIndex = 0;
      if (intersections) {
        intersections.push(intersection);
      } else {
        return intersection;
      }
    }
  }
  return null;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/TriangleUtilities.js
import { Vector2 as Vector24, Vector3 as Vector37, Triangle as Triangle3 } from "three";
function setTriangle(tri, i, index, pos) {
  const ta = tri.a;
  const tb = tri.b;
  const tc = tri.c;
  let i0 = i;
  let i1 = i + 1;
  let i2 = i + 2;
  if (index) {
    i0 = index.getX(i0);
    i1 = index.getX(i1);
    i2 = index.getX(i2);
  }
  ta.x = pos.getX(i0);
  ta.y = pos.getY(i0);
  ta.z = pos.getZ(i0);
  tb.x = pos.getX(i1);
  tb.y = pos.getY(i1);
  tb.z = pos.getZ(i1);
  tc.x = pos.getX(i2);
  tc.y = pos.getY(i2);
  tc.z = pos.getZ(i2);
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/iterationUtils.generated.js
function intersectTris(bvh, materialOrSide, ray, offset, count, intersections, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  for (let i = offset, end = offset + count; i < end; i++) {
    intersectTri(geometry, materialOrSide, ray, i, intersections, near, far);
  }
}
function intersectClosestTri(bvh, materialOrSide, ray, offset, count, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  let dist = Infinity;
  let res = null;
  for (let i = offset, end = offset + count; i < end; i++) {
    let intersection;
    intersection = intersectTri(geometry, materialOrSide, ray, i, null, near, far);
    if (intersection && intersection.distance < dist) {
      res = intersection;
      dist = intersection.distance;
    }
  }
  return res;
}
function iterateOverTriangles(offset, count, bvh, intersectsTriangleFunc, contained, depth, triangle4) {
  const { geometry } = bvh;
  const { index } = geometry;
  const pos = geometry.attributes.position;
  for (let i = offset, l = count + offset; i < l; i++) {
    let tri;
    tri = i;
    setTriangle(triangle4, tri * 3, index, pos);
    triangle4.needsUpdate = true;
    if (intersectsTriangleFunc(triangle4, tri, contained, depth)) {
      return true;
    }
  }
  return false;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/refit.generated.js
function refit(bvh, nodeIndices = null) {
  if (nodeIndices && Array.isArray(nodeIndices)) {
    nodeIndices = new Set(nodeIndices);
  }
  const geometry = bvh.geometry;
  const indexArr = geometry.index ? geometry.index.array : null;
  const posAttr = geometry.attributes.position;
  let buffer, uint32Array, uint16Array, float32Array;
  let byteOffset = 0;
  const roots = bvh._roots;
  for (let i = 0, l = roots.length; i < l; i++) {
    buffer = roots[i];
    uint32Array = new Uint32Array(buffer);
    uint16Array = new Uint16Array(buffer);
    float32Array = new Float32Array(buffer);
    _traverse2(0, byteOffset);
    byteOffset += buffer.byteLength;
  }
  function _traverse2(nodeIndex32, byteOffset2, force = false) {
    const nodeIndex16 = nodeIndex32 * 2;
    if (IS_LEAF(nodeIndex16, uint16Array)) {
      const offset = OFFSET(nodeIndex32, uint32Array);
      const count = COUNT(nodeIndex16, uint16Array);
      let minx = Infinity;
      let miny = Infinity;
      let minz = Infinity;
      let maxx = -Infinity;
      let maxy = -Infinity;
      let maxz = -Infinity;
      for (let i = 3 * offset, l = 3 * (offset + count); i < l; i++) {
        let index = indexArr[i];
        const x = posAttr.getX(index);
        const y = posAttr.getY(index);
        const z = posAttr.getZ(index);
        if (x < minx) minx = x;
        if (x > maxx) maxx = x;
        if (y < miny) miny = y;
        if (y > maxy) maxy = y;
        if (z < minz) minz = z;
        if (z > maxz) maxz = z;
      }
      if (float32Array[nodeIndex32 + 0] !== minx || float32Array[nodeIndex32 + 1] !== miny || float32Array[nodeIndex32 + 2] !== minz || float32Array[nodeIndex32 + 3] !== maxx || float32Array[nodeIndex32 + 4] !== maxy || float32Array[nodeIndex32 + 5] !== maxz) {
        float32Array[nodeIndex32 + 0] = minx;
        float32Array[nodeIndex32 + 1] = miny;
        float32Array[nodeIndex32 + 2] = minz;
        float32Array[nodeIndex32 + 3] = maxx;
        float32Array[nodeIndex32 + 4] = maxy;
        float32Array[nodeIndex32 + 5] = maxz;
        return true;
      } else {
        return false;
      }
    } else {
      const left = LEFT_NODE(nodeIndex32);
      const right = RIGHT_NODE(nodeIndex32, uint32Array);
      let forceChildren = force;
      let includesLeft = false;
      let includesRight = false;
      if (nodeIndices) {
        if (!forceChildren) {
          const leftNodeId = left / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          const rightNodeId = right / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          includesLeft = nodeIndices.has(leftNodeId);
          includesRight = nodeIndices.has(rightNodeId);
          forceChildren = !includesLeft && !includesRight;
        }
      } else {
        includesLeft = true;
        includesRight = true;
      }
      const traverseLeft = forceChildren || includesLeft;
      const traverseRight = forceChildren || includesRight;
      let leftChange = false;
      if (traverseLeft) {
        leftChange = _traverse2(left, byteOffset2, forceChildren);
      }
      let rightChange = false;
      if (traverseRight) {
        rightChange = _traverse2(right, byteOffset2, forceChildren);
      }
      const didChange = leftChange || rightChange;
      if (didChange) {
        for (let i = 0; i < 3; i++) {
          const left_i = left + i;
          const right_i = right + i;
          const minLeftValue = float32Array[left_i];
          const maxLeftValue = float32Array[left_i + 3];
          const minRightValue = float32Array[right_i];
          const maxRightValue = float32Array[right_i + 3];
          float32Array[nodeIndex32 + i] = minLeftValue < minRightValue ? minLeftValue : minRightValue;
          float32Array[nodeIndex32 + i + 3] = maxLeftValue > maxRightValue ? maxLeftValue : maxRightValue;
        }
      }
      return didChange;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/intersectUtils.js
function intersectsNodeBounds(nodeIndex32, array, ray, near, far) {
  let tmin, tmax, tymin, tymax, tzmin, tzmax;
  const invdirx = 1 / ray.direction.x, invdiry = 1 / ray.direction.y, invdirz = 1 / ray.direction.z;
  const ox = ray.origin.x;
  const oy = ray.origin.y;
  const oz = ray.origin.z;
  let minx = array[nodeIndex32];
  let maxx = array[nodeIndex32 + 3];
  let miny = array[nodeIndex32 + 1];
  let maxy = array[nodeIndex32 + 3 + 1];
  let minz = array[nodeIndex32 + 2];
  let maxz = array[nodeIndex32 + 3 + 2];
  if (invdirx >= 0) {
    tmin = (minx - ox) * invdirx;
    tmax = (maxx - ox) * invdirx;
  } else {
    tmin = (maxx - ox) * invdirx;
    tmax = (minx - ox) * invdirx;
  }
  if (invdiry >= 0) {
    tymin = (miny - oy) * invdiry;
    tymax = (maxy - oy) * invdiry;
  } else {
    tymin = (maxy - oy) * invdiry;
    tymax = (miny - oy) * invdiry;
  }
  if (tmin > tymax || tymin > tmax) return false;
  if (tymin > tmin || isNaN(tmin)) tmin = tymin;
  if (tymax < tmax || isNaN(tmax)) tmax = tymax;
  if (invdirz >= 0) {
    tzmin = (minz - oz) * invdirz;
    tzmax = (maxz - oz) * invdirz;
  } else {
    tzmin = (maxz - oz) * invdirz;
    tzmax = (minz - oz) * invdirz;
  }
  if (tmin > tzmax || tzmin > tmax) return false;
  if (tzmin > tmin || tmin !== tmin) tmin = tzmin;
  if (tzmax < tmax || tmax !== tmax) tmax = tzmax;
  return tmin <= far && tmax >= near;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/utils/iterationUtils_indirect.generated.js
function intersectTris_indirect(bvh, materialOrSide, ray, offset, count, intersections, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  for (let i = offset, end = offset + count; i < end; i++) {
    let vi = _indirectBuffer ? _indirectBuffer[i] : i;
    intersectTri(geometry, materialOrSide, ray, vi, intersections, near, far);
  }
}
function intersectClosestTri_indirect(bvh, materialOrSide, ray, offset, count, near, far) {
  const { geometry, _indirectBuffer } = bvh;
  let dist = Infinity;
  let res = null;
  for (let i = offset, end = offset + count; i < end; i++) {
    let intersection;
    intersection = intersectTri(geometry, materialOrSide, ray, _indirectBuffer ? _indirectBuffer[i] : i, null, near, far);
    if (intersection && intersection.distance < dist) {
      res = intersection;
      dist = intersection.distance;
    }
  }
  return res;
}
function iterateOverTriangles_indirect(offset, count, bvh, intersectsTriangleFunc, contained, depth, triangle4) {
  const { geometry } = bvh;
  const { index } = geometry;
  const pos = geometry.attributes.position;
  for (let i = offset, l = count + offset; i < l; i++) {
    let tri;
    tri = bvh.resolveTriangleIndex(i);
    setTriangle(triangle4, tri * 3, index, pos);
    triangle4.needsUpdate = true;
    if (intersectsTriangleFunc(triangle4, tri, contained, depth)) {
      return true;
    }
  }
  return false;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycast.generated.js
function raycast(bvh, root, materialOrSide, ray, intersects, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    _raycast(0, bvh, materialOrSide, ray, intersects, near, far);
  }
  BufferStack.clearBuffer();
}
function _raycast(nodeIndex32, bvh, materialOrSide, ray, intersects, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  const nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    intersectTris(bvh, materialOrSide, ray, offset, count, intersects, near, far);
  } else {
    const leftIndex = LEFT_NODE(nodeIndex32);
    if (intersectsNodeBounds(leftIndex, float32Array, ray, near, far)) {
      _raycast(leftIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
    const rightIndex = RIGHT_NODE(nodeIndex32, uint32Array);
    if (intersectsNodeBounds(rightIndex, float32Array, ray, near, far)) {
      _raycast(rightIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycastFirst.generated.js
var _xyzFields = ["x", "y", "z"];
function raycastFirst(bvh, root, materialOrSide, ray, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  let result = null;
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    result = _raycastFirst(0, bvh, materialOrSide, ray, near, far);
  }
  BufferStack.clearBuffer();
  return result;
}
function _raycastFirst(nodeIndex32, bvh, materialOrSide, ray, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    return intersectClosestTri(bvh, materialOrSide, ray, offset, count, near, far);
  } else {
    const splitAxis = SPLIT_AXIS(nodeIndex32, uint32Array);
    const xyzAxis = _xyzFields[splitAxis];
    const rayDir = ray.direction[xyzAxis];
    const leftToRight = rayDir >= 0;
    let c1, c2;
    if (leftToRight) {
      c1 = LEFT_NODE(nodeIndex32);
      c2 = RIGHT_NODE(nodeIndex32, uint32Array);
    } else {
      c1 = RIGHT_NODE(nodeIndex32, uint32Array);
      c2 = LEFT_NODE(nodeIndex32);
    }
    const c1Intersection = intersectsNodeBounds(c1, float32Array, ray, near, far);
    const c1Result = c1Intersection ? _raycastFirst(c1, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result) {
      const point = c1Result.point[xyzAxis];
      const isOutside = leftToRight ? point <= float32Array[c2 + splitAxis] : (
        // min bounding data
        point >= float32Array[c2 + splitAxis + 3]
      );
      if (isOutside) {
        return c1Result;
      }
    }
    const c2Intersection = intersectsNodeBounds(c2, float32Array, ray, near, far);
    const c2Result = c2Intersection ? _raycastFirst(c2, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result && c2Result) {
      return c1Result.distance <= c2Result.distance ? c1Result : c2Result;
    } else {
      return c1Result || c2Result || null;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/intersectsGeometry.generated.js
import { Box3 as Box35, Matrix4 as Matrix43 } from "three";
var boundingBox = /* @__PURE__ */ new Box35();
var triangle = /* @__PURE__ */ new ExtendedTriangle();
var triangle2 = /* @__PURE__ */ new ExtendedTriangle();
var invertedMat = /* @__PURE__ */ new Matrix43();
var obb = /* @__PURE__ */ new OrientedBox();
var obb2 = /* @__PURE__ */ new OrientedBox();
function intersectsGeometry(bvh, root, otherGeometry, geometryToBvh) {
  BufferStack.setBuffer(bvh._roots[root]);
  const result = _intersectsGeometry(0, bvh, otherGeometry, geometryToBvh);
  BufferStack.clearBuffer();
  return result;
}
function _intersectsGeometry(nodeIndex32, bvh, otherGeometry, geometryToBvh, cachedObb = null) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  if (cachedObb === null) {
    if (!otherGeometry.boundingBox) {
      otherGeometry.computeBoundingBox();
    }
    obb.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
    cachedObb = obb;
  }
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const thisGeometry = bvh.geometry;
    const thisIndex = thisGeometry.index;
    const thisPos = thisGeometry.attributes.position;
    const otherIndex = otherGeometry.index;
    const otherPos = otherGeometry.attributes.position;
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    invertedMat.copy(geometryToBvh).invert();
    if (otherGeometry.boundsTree) {
      arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, obb2);
      obb2.matrix.copy(invertedMat);
      obb2.needsUpdate = true;
      const res = otherGeometry.boundsTree.shapecast({
        intersectsBounds: (box) => obb2.intersectsBox(box),
        intersectsTriangle: (tri) => {
          tri.a.applyMatrix4(geometryToBvh);
          tri.b.applyMatrix4(geometryToBvh);
          tri.c.applyMatrix4(geometryToBvh);
          tri.needsUpdate = true;
          for (let i = offset * 3, l = (count + offset) * 3; i < l; i += 3) {
            setTriangle(triangle2, i, thisIndex, thisPos);
            triangle2.needsUpdate = true;
            if (tri.intersectsTriangle(triangle2)) {
              return true;
            }
          }
          return false;
        }
      });
      return res;
    } else {
      const otherTriangleCount = getTriCount(otherGeometry);
      for (let i = offset * 3, l = (count + offset) * 3; i < l; i += 3) {
        setTriangle(triangle, i, thisIndex, thisPos);
        triangle.a.applyMatrix4(invertedMat);
        triangle.b.applyMatrix4(invertedMat);
        triangle.c.applyMatrix4(invertedMat);
        triangle.needsUpdate = true;
        for (let i2 = 0, l2 = otherTriangleCount * 3; i2 < l2; i2 += 3) {
          setTriangle(triangle2, i2, otherIndex, otherPos);
          triangle2.needsUpdate = true;
          if (triangle.intersectsTriangle(triangle2)) {
            return true;
          }
        }
      }
    }
  } else {
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    arrayToBox(BOUNDING_DATA_INDEX(left), float32Array, boundingBox);
    const leftIntersection = cachedObb.intersectsBox(boundingBox) && _intersectsGeometry(left, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (leftIntersection) return true;
    arrayToBox(BOUNDING_DATA_INDEX(right), float32Array, boundingBox);
    const rightIntersection = cachedObb.intersectsBox(boundingBox) && _intersectsGeometry(right, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (rightIntersection) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToGeometry.generated.js
import { Matrix4 as Matrix44, Vector3 as Vector38 } from "three";
var tempMatrix = /* @__PURE__ */ new Matrix44();
var obb3 = /* @__PURE__ */ new OrientedBox();
var obb22 = /* @__PURE__ */ new OrientedBox();
var temp12 = /* @__PURE__ */ new Vector38();
var temp2 = /* @__PURE__ */ new Vector38();
var temp3 = /* @__PURE__ */ new Vector38();
var temp4 = /* @__PURE__ */ new Vector38();
function closestPointToGeometry(bvh, otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
  if (!otherGeometry.boundingBox) {
    otherGeometry.computeBoundingBox();
  }
  obb3.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
  obb3.needsUpdate = true;
  const geometry = bvh.geometry;
  const pos = geometry.attributes.position;
  const index = geometry.index;
  const otherPos = otherGeometry.attributes.position;
  const otherIndex = otherGeometry.index;
  const triangle4 = ExtendedTrianglePool.getPrimitive();
  const triangle23 = ExtendedTrianglePool.getPrimitive();
  let tempTarget1 = temp12;
  let tempTargetDest1 = temp2;
  let tempTarget2 = null;
  let tempTargetDest2 = null;
  if (target2) {
    tempTarget2 = temp3;
    tempTargetDest2 = temp4;
  }
  let closestDistance = Infinity;
  let closestDistanceTriIndex = null;
  let closestDistanceOtherTriIndex = null;
  tempMatrix.copy(geometryToBvh).invert();
  obb22.matrix.copy(tempMatrix);
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        return obb3.distanceToBox(box);
      },
      intersectsBounds: (box, isLeaf, score) => {
        if (score < closestDistance && score < maxThreshold) {
          if (isLeaf) {
            obb22.min.copy(box.min);
            obb22.max.copy(box.max);
            obb22.needsUpdate = true;
          }
          return true;
        }
        return false;
      },
      intersectsRange: (offset, count) => {
        if (otherGeometry.boundsTree) {
          const otherBvh = otherGeometry.boundsTree;
          return otherBvh.shapecast({
            boundsTraverseOrder: (box) => {
              return obb22.distanceToBox(box);
            },
            intersectsBounds: (box, isLeaf, score) => {
              return score < closestDistance && score < maxThreshold;
            },
            intersectsRange: (otherOffset, otherCount) => {
              for (let i2 = otherOffset, l2 = otherOffset + otherCount; i2 < l2; i2++) {
                setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
                triangle23.a.applyMatrix4(geometryToBvh);
                triangle23.b.applyMatrix4(geometryToBvh);
                triangle23.c.applyMatrix4(geometryToBvh);
                triangle23.needsUpdate = true;
                for (let i = offset, l = offset + count; i < l; i++) {
                  setTriangle(triangle4, 3 * i, index, pos);
                  triangle4.needsUpdate = true;
                  const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
                  if (dist < closestDistance) {
                    tempTargetDest1.copy(tempTarget1);
                    if (tempTargetDest2) {
                      tempTargetDest2.copy(tempTarget2);
                    }
                    closestDistance = dist;
                    closestDistanceTriIndex = i;
                    closestDistanceOtherTriIndex = i2;
                  }
                  if (dist < minThreshold) {
                    return true;
                  }
                }
              }
            }
          });
        } else {
          const triCount = getTriCount(otherGeometry);
          for (let i2 = 0, l2 = triCount; i2 < l2; i2++) {
            setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
            triangle23.a.applyMatrix4(geometryToBvh);
            triangle23.b.applyMatrix4(geometryToBvh);
            triangle23.c.applyMatrix4(geometryToBvh);
            triangle23.needsUpdate = true;
            for (let i = offset, l = offset + count; i < l; i++) {
              setTriangle(triangle4, 3 * i, index, pos);
              triangle4.needsUpdate = true;
              const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
              if (dist < closestDistance) {
                tempTargetDest1.copy(tempTarget1);
                if (tempTargetDest2) {
                  tempTargetDest2.copy(tempTarget2);
                }
                closestDistance = dist;
                closestDistanceTriIndex = i;
                closestDistanceOtherTriIndex = i2;
              }
              if (dist < minThreshold) {
                return true;
              }
            }
          }
        }
      }
    }
  );
  ExtendedTrianglePool.releasePrimitive(triangle4);
  ExtendedTrianglePool.releasePrimitive(triangle23);
  if (closestDistance === Infinity) {
    return null;
  }
  if (!target1.point) {
    target1.point = tempTargetDest1.clone();
  } else {
    target1.point.copy(tempTargetDest1);
  }
  target1.distance = closestDistance, target1.faceIndex = closestDistanceTriIndex;
  if (target2) {
    if (!target2.point) target2.point = tempTargetDest2.clone();
    else target2.point.copy(tempTargetDest2);
    target2.point.applyMatrix4(tempMatrix);
    tempTargetDest1.applyMatrix4(tempMatrix);
    target2.distance = tempTargetDest1.sub(target2.point).length();
    target2.faceIndex = closestDistanceOtherTriIndex;
  }
  return target1;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/refit_indirect.generated.js
function refit_indirect(bvh, nodeIndices = null) {
  if (nodeIndices && Array.isArray(nodeIndices)) {
    nodeIndices = new Set(nodeIndices);
  }
  const geometry = bvh.geometry;
  const indexArr = geometry.index ? geometry.index.array : null;
  const posAttr = geometry.attributes.position;
  let buffer, uint32Array, uint16Array, float32Array;
  let byteOffset = 0;
  const roots = bvh._roots;
  for (let i = 0, l = roots.length; i < l; i++) {
    buffer = roots[i];
    uint32Array = new Uint32Array(buffer);
    uint16Array = new Uint16Array(buffer);
    float32Array = new Float32Array(buffer);
    _traverse2(0, byteOffset);
    byteOffset += buffer.byteLength;
  }
  function _traverse2(nodeIndex32, byteOffset2, force = false) {
    const nodeIndex16 = nodeIndex32 * 2;
    if (IS_LEAF(nodeIndex16, uint16Array)) {
      const offset = OFFSET(nodeIndex32, uint32Array);
      const count = COUNT(nodeIndex16, uint16Array);
      let minx = Infinity;
      let miny = Infinity;
      let minz = Infinity;
      let maxx = -Infinity;
      let maxy = -Infinity;
      let maxz = -Infinity;
      for (let i = offset, l = offset + count; i < l; i++) {
        const t = 3 * bvh.resolveTriangleIndex(i);
        for (let j = 0; j < 3; j++) {
          let index = t + j;
          index = indexArr ? indexArr[index] : index;
          const x = posAttr.getX(index);
          const y = posAttr.getY(index);
          const z = posAttr.getZ(index);
          if (x < minx) minx = x;
          if (x > maxx) maxx = x;
          if (y < miny) miny = y;
          if (y > maxy) maxy = y;
          if (z < minz) minz = z;
          if (z > maxz) maxz = z;
        }
      }
      if (float32Array[nodeIndex32 + 0] !== minx || float32Array[nodeIndex32 + 1] !== miny || float32Array[nodeIndex32 + 2] !== minz || float32Array[nodeIndex32 + 3] !== maxx || float32Array[nodeIndex32 + 4] !== maxy || float32Array[nodeIndex32 + 5] !== maxz) {
        float32Array[nodeIndex32 + 0] = minx;
        float32Array[nodeIndex32 + 1] = miny;
        float32Array[nodeIndex32 + 2] = minz;
        float32Array[nodeIndex32 + 3] = maxx;
        float32Array[nodeIndex32 + 4] = maxy;
        float32Array[nodeIndex32 + 5] = maxz;
        return true;
      } else {
        return false;
      }
    } else {
      const left = LEFT_NODE(nodeIndex32);
      const right = RIGHT_NODE(nodeIndex32, uint32Array);
      let forceChildren = force;
      let includesLeft = false;
      let includesRight = false;
      if (nodeIndices) {
        if (!forceChildren) {
          const leftNodeId = left / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          const rightNodeId = right / UINT32_PER_NODE + byteOffset2 / BYTES_PER_NODE;
          includesLeft = nodeIndices.has(leftNodeId);
          includesRight = nodeIndices.has(rightNodeId);
          forceChildren = !includesLeft && !includesRight;
        }
      } else {
        includesLeft = true;
        includesRight = true;
      }
      const traverseLeft = forceChildren || includesLeft;
      const traverseRight = forceChildren || includesRight;
      let leftChange = false;
      if (traverseLeft) {
        leftChange = _traverse2(left, byteOffset2, forceChildren);
      }
      let rightChange = false;
      if (traverseRight) {
        rightChange = _traverse2(right, byteOffset2, forceChildren);
      }
      const didChange = leftChange || rightChange;
      if (didChange) {
        for (let i = 0; i < 3; i++) {
          const left_i = left + i;
          const right_i = right + i;
          const minLeftValue = float32Array[left_i];
          const maxLeftValue = float32Array[left_i + 3];
          const minRightValue = float32Array[right_i];
          const maxRightValue = float32Array[right_i + 3];
          float32Array[nodeIndex32 + i] = minLeftValue < minRightValue ? minLeftValue : minRightValue;
          float32Array[nodeIndex32 + i + 3] = maxLeftValue > maxRightValue ? maxLeftValue : maxRightValue;
        }
      }
      return didChange;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycast_indirect.generated.js
function raycast_indirect(bvh, root, materialOrSide, ray, intersects, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    _raycast2(0, bvh, materialOrSide, ray, intersects, near, far);
  }
  BufferStack.clearBuffer();
}
function _raycast2(nodeIndex32, bvh, materialOrSide, ray, intersects, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  const nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    intersectTris_indirect(bvh, materialOrSide, ray, offset, count, intersects, near, far);
  } else {
    const leftIndex = LEFT_NODE(nodeIndex32);
    if (intersectsNodeBounds(leftIndex, float32Array, ray, near, far)) {
      _raycast2(leftIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
    const rightIndex = RIGHT_NODE(nodeIndex32, uint32Array);
    if (intersectsNodeBounds(rightIndex, float32Array, ray, near, far)) {
      _raycast2(rightIndex, bvh, materialOrSide, ray, intersects, near, far);
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/raycastFirst_indirect.generated.js
var _xyzFields2 = ["x", "y", "z"];
function raycastFirst_indirect(bvh, root, materialOrSide, ray, near, far) {
  BufferStack.setBuffer(bvh._roots[root]);
  let result = null;
  if (intersectsNodeBounds(0, BufferStack.float32Array, ray, near, far)) {
    result = _raycastFirst2(0, bvh, materialOrSide, ray, near, far);
  }
  BufferStack.clearBuffer();
  return result;
}
function _raycastFirst2(nodeIndex32, bvh, materialOrSide, ray, near, far) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    return intersectClosestTri_indirect(bvh, materialOrSide, ray, offset, count, near, far);
  } else {
    const splitAxis = SPLIT_AXIS(nodeIndex32, uint32Array);
    const xyzAxis = _xyzFields2[splitAxis];
    const rayDir = ray.direction[xyzAxis];
    const leftToRight = rayDir >= 0;
    let c1, c2;
    if (leftToRight) {
      c1 = LEFT_NODE(nodeIndex32);
      c2 = RIGHT_NODE(nodeIndex32, uint32Array);
    } else {
      c1 = RIGHT_NODE(nodeIndex32, uint32Array);
      c2 = LEFT_NODE(nodeIndex32);
    }
    const c1Intersection = intersectsNodeBounds(c1, float32Array, ray, near, far);
    const c1Result = c1Intersection ? _raycastFirst2(c1, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result) {
      const point = c1Result.point[xyzAxis];
      const isOutside = leftToRight ? point <= float32Array[c2 + splitAxis] : (
        // min bounding data
        point >= float32Array[c2 + splitAxis + 3]
      );
      if (isOutside) {
        return c1Result;
      }
    }
    const c2Intersection = intersectsNodeBounds(c2, float32Array, ray, near, far);
    const c2Result = c2Intersection ? _raycastFirst2(c2, bvh, materialOrSide, ray, near, far) : null;
    if (c1Result && c2Result) {
      return c1Result.distance <= c2Result.distance ? c1Result : c2Result;
    } else {
      return c1Result || c2Result || null;
    }
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/intersectsGeometry_indirect.generated.js
import { Box3 as Box36, Matrix4 as Matrix45 } from "three";
var boundingBox2 = /* @__PURE__ */ new Box36();
var triangle3 = /* @__PURE__ */ new ExtendedTriangle();
var triangle22 = /* @__PURE__ */ new ExtendedTriangle();
var invertedMat2 = /* @__PURE__ */ new Matrix45();
var obb4 = /* @__PURE__ */ new OrientedBox();
var obb23 = /* @__PURE__ */ new OrientedBox();
function intersectsGeometry_indirect(bvh, root, otherGeometry, geometryToBvh) {
  BufferStack.setBuffer(bvh._roots[root]);
  const result = _intersectsGeometry2(0, bvh, otherGeometry, geometryToBvh);
  BufferStack.clearBuffer();
  return result;
}
function _intersectsGeometry2(nodeIndex32, bvh, otherGeometry, geometryToBvh, cachedObb = null) {
  const { float32Array, uint16Array, uint32Array } = BufferStack;
  let nodeIndex16 = nodeIndex32 * 2;
  if (cachedObb === null) {
    if (!otherGeometry.boundingBox) {
      otherGeometry.computeBoundingBox();
    }
    obb4.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
    cachedObb = obb4;
  }
  const isLeaf = IS_LEAF(nodeIndex16, uint16Array);
  if (isLeaf) {
    const thisGeometry = bvh.geometry;
    const thisIndex = thisGeometry.index;
    const thisPos = thisGeometry.attributes.position;
    const otherIndex = otherGeometry.index;
    const otherPos = otherGeometry.attributes.position;
    const offset = OFFSET(nodeIndex32, uint32Array);
    const count = COUNT(nodeIndex16, uint16Array);
    invertedMat2.copy(geometryToBvh).invert();
    if (otherGeometry.boundsTree) {
      arrayToBox(BOUNDING_DATA_INDEX(nodeIndex32), float32Array, obb23);
      obb23.matrix.copy(invertedMat2);
      obb23.needsUpdate = true;
      const res = otherGeometry.boundsTree.shapecast({
        intersectsBounds: (box) => obb23.intersectsBox(box),
        intersectsTriangle: (tri) => {
          tri.a.applyMatrix4(geometryToBvh);
          tri.b.applyMatrix4(geometryToBvh);
          tri.c.applyMatrix4(geometryToBvh);
          tri.needsUpdate = true;
          for (let i = offset, l = count + offset; i < l; i++) {
            setTriangle(triangle22, 3 * bvh.resolveTriangleIndex(i), thisIndex, thisPos);
            triangle22.needsUpdate = true;
            if (tri.intersectsTriangle(triangle22)) {
              return true;
            }
          }
          return false;
        }
      });
      return res;
    } else {
      const otherTriangleCount = getTriCount(otherGeometry);
      for (let i = offset, l = count + offset; i < l; i++) {
        const ti = bvh.resolveTriangleIndex(i);
        setTriangle(triangle3, 3 * ti, thisIndex, thisPos);
        triangle3.a.applyMatrix4(invertedMat2);
        triangle3.b.applyMatrix4(invertedMat2);
        triangle3.c.applyMatrix4(invertedMat2);
        triangle3.needsUpdate = true;
        for (let i2 = 0, l2 = otherTriangleCount * 3; i2 < l2; i2 += 3) {
          setTriangle(triangle22, i2, otherIndex, otherPos);
          triangle22.needsUpdate = true;
          if (triangle3.intersectsTriangle(triangle22)) {
            return true;
          }
        }
      }
    }
  } else {
    const left = LEFT_NODE(nodeIndex32);
    const right = RIGHT_NODE(nodeIndex32, uint32Array);
    arrayToBox(BOUNDING_DATA_INDEX(left), float32Array, boundingBox2);
    const leftIntersection = cachedObb.intersectsBox(boundingBox2) && _intersectsGeometry2(left, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (leftIntersection) return true;
    arrayToBox(BOUNDING_DATA_INDEX(right), float32Array, boundingBox2);
    const rightIntersection = cachedObb.intersectsBox(boundingBox2) && _intersectsGeometry2(right, bvh, otherGeometry, geometryToBvh, cachedObb);
    if (rightIntersection) return true;
    return false;
  }
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/cast/closestPointToGeometry_indirect.generated.js
import { Matrix4 as Matrix46, Vector3 as Vector39 } from "three";
var tempMatrix2 = /* @__PURE__ */ new Matrix46();
var obb5 = /* @__PURE__ */ new OrientedBox();
var obb24 = /* @__PURE__ */ new OrientedBox();
var temp13 = /* @__PURE__ */ new Vector39();
var temp22 = /* @__PURE__ */ new Vector39();
var temp32 = /* @__PURE__ */ new Vector39();
var temp42 = /* @__PURE__ */ new Vector39();
function closestPointToGeometry_indirect(bvh, otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
  if (!otherGeometry.boundingBox) {
    otherGeometry.computeBoundingBox();
  }
  obb5.set(otherGeometry.boundingBox.min, otherGeometry.boundingBox.max, geometryToBvh);
  obb5.needsUpdate = true;
  const geometry = bvh.geometry;
  const pos = geometry.attributes.position;
  const index = geometry.index;
  const otherPos = otherGeometry.attributes.position;
  const otherIndex = otherGeometry.index;
  const triangle4 = ExtendedTrianglePool.getPrimitive();
  const triangle23 = ExtendedTrianglePool.getPrimitive();
  let tempTarget1 = temp13;
  let tempTargetDest1 = temp22;
  let tempTarget2 = null;
  let tempTargetDest2 = null;
  if (target2) {
    tempTarget2 = temp32;
    tempTargetDest2 = temp42;
  }
  let closestDistance = Infinity;
  let closestDistanceTriIndex = null;
  let closestDistanceOtherTriIndex = null;
  tempMatrix2.copy(geometryToBvh).invert();
  obb24.matrix.copy(tempMatrix2);
  bvh.shapecast(
    {
      boundsTraverseOrder: (box) => {
        return obb5.distanceToBox(box);
      },
      intersectsBounds: (box, isLeaf, score) => {
        if (score < closestDistance && score < maxThreshold) {
          if (isLeaf) {
            obb24.min.copy(box.min);
            obb24.max.copy(box.max);
            obb24.needsUpdate = true;
          }
          return true;
        }
        return false;
      },
      intersectsRange: (offset, count) => {
        if (otherGeometry.boundsTree) {
          const otherBvh = otherGeometry.boundsTree;
          return otherBvh.shapecast({
            boundsTraverseOrder: (box) => {
              return obb24.distanceToBox(box);
            },
            intersectsBounds: (box, isLeaf, score) => {
              return score < closestDistance && score < maxThreshold;
            },
            intersectsRange: (otherOffset, otherCount) => {
              for (let i2 = otherOffset, l2 = otherOffset + otherCount; i2 < l2; i2++) {
                const ti2 = otherBvh.resolveTriangleIndex(i2);
                setTriangle(triangle23, 3 * ti2, otherIndex, otherPos);
                triangle23.a.applyMatrix4(geometryToBvh);
                triangle23.b.applyMatrix4(geometryToBvh);
                triangle23.c.applyMatrix4(geometryToBvh);
                triangle23.needsUpdate = true;
                for (let i = offset, l = offset + count; i < l; i++) {
                  const ti = bvh.resolveTriangleIndex(i);
                  setTriangle(triangle4, 3 * ti, index, pos);
                  triangle4.needsUpdate = true;
                  const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
                  if (dist < closestDistance) {
                    tempTargetDest1.copy(tempTarget1);
                    if (tempTargetDest2) {
                      tempTargetDest2.copy(tempTarget2);
                    }
                    closestDistance = dist;
                    closestDistanceTriIndex = i;
                    closestDistanceOtherTriIndex = i2;
                  }
                  if (dist < minThreshold) {
                    return true;
                  }
                }
              }
            }
          });
        } else {
          const triCount = getTriCount(otherGeometry);
          for (let i2 = 0, l2 = triCount; i2 < l2; i2++) {
            setTriangle(triangle23, 3 * i2, otherIndex, otherPos);
            triangle23.a.applyMatrix4(geometryToBvh);
            triangle23.b.applyMatrix4(geometryToBvh);
            triangle23.c.applyMatrix4(geometryToBvh);
            triangle23.needsUpdate = true;
            for (let i = offset, l = offset + count; i < l; i++) {
              const ti = bvh.resolveTriangleIndex(i);
              setTriangle(triangle4, 3 * ti, index, pos);
              triangle4.needsUpdate = true;
              const dist = triangle4.distanceToTriangle(triangle23, tempTarget1, tempTarget2);
              if (dist < closestDistance) {
                tempTargetDest1.copy(tempTarget1);
                if (tempTargetDest2) {
                  tempTargetDest2.copy(tempTarget2);
                }
                closestDistance = dist;
                closestDistanceTriIndex = i;
                closestDistanceOtherTriIndex = i2;
              }
              if (dist < minThreshold) {
                return true;
              }
            }
          }
        }
      }
    }
  );
  ExtendedTrianglePool.releasePrimitive(triangle4);
  ExtendedTrianglePool.releasePrimitive(triangle23);
  if (closestDistance === Infinity) {
    return null;
  }
  if (!target1.point) {
    target1.point = tempTargetDest1.clone();
  } else {
    target1.point.copy(tempTargetDest1);
  }
  target1.distance = closestDistance, target1.faceIndex = closestDistanceTriIndex;
  if (target2) {
    if (!target2.point) target2.point = tempTargetDest2.clone();
    else target2.point.copy(tempTargetDest2);
    target2.point.applyMatrix4(tempMatrix2);
    tempTargetDest1.applyMatrix4(tempMatrix2);
    target2.distance = tempTargetDest1.sub(target2.point).length();
    target2.faceIndex = closestDistanceOtherTriIndex;
  }
  return target1;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/GeometryRayIntersectUtilities.js
function convertRaycastIntersect(hit, object, raycaster) {
  if (hit === null) {
    return null;
  }
  hit.point.applyMatrix4(object.matrixWorld);
  hit.distance = hit.point.distanceTo(raycaster.ray.origin);
  hit.object = object;
  return hit;
}

// ../home/sandbox/node_modules/three-mesh-bvh/src/core/MeshBVH.js
var _obb = /* @__PURE__ */ new OrientedBox();
var _ray = /* @__PURE__ */ new Ray();
var _direction = /* @__PURE__ */ new Vector310();
var _inverseMatrix = /* @__PURE__ */ new Matrix47();
var _worldScale = /* @__PURE__ */ new Vector310();
var _getters = ["getX", "getY", "getZ"];
var MeshBVH = class _MeshBVH extends GeometryBVH {
  /**
   * Generates a representation of the complete bounds tree and the geometry index buffer which
   * can be used to recreate a bounds tree using the `deserialize` function. The `serialize` and
   * `deserialize` functions can be used to generate a MeshBVH asynchronously in a background web
   * worker to prevent the main thread from stuttering. The BVH roots buffer stored in the
   * serialized representation are the same as the ones used by the original BVH so they should
   * not be modified. If `SharedArrayBuffers` are used then the same BVH memory can be used for
   * multiple BVH in multiple WebWorkers.
   *
   * @static
   * @param {MeshBVH} bvh - The BVH to serialize.
   * @param {Object} [options]
   * @param {boolean} [options.cloneBuffers=true] - If `true`, the index and BVH root buffers
   *   are cloned so the serialized data is independent of the live BVH.
   * @returns {SerializedBVH}
   */
  static serialize(bvh, options = {}) {
    options = {
      cloneBuffers: true,
      ...options
    };
    const geometry = bvh.geometry;
    const rootData = bvh._roots;
    const indirectBuffer = bvh._indirectBuffer;
    const indexAttribute = geometry.getIndex();
    const result = {
      version: 1,
      roots: null,
      index: null,
      indirectBuffer: null
    };
    if (options.cloneBuffers) {
      result.roots = rootData.map((root) => root.slice());
      result.index = indexAttribute ? indexAttribute.array.slice() : null;
      result.indirectBuffer = indirectBuffer ? indirectBuffer.slice() : null;
    } else {
      result.roots = rootData;
      result.index = indexAttribute ? indexAttribute.array : null;
      result.indirectBuffer = indirectBuffer;
    }
    return result;
  }
  /**
   * Returns a new MeshBVH instance from the serialized data. `geometry` is the geometry used
   * to generate the original BVH `data` was derived from. The root buffers stored in `data`
   * are set directly on the new BVH so the memory is shared.
   *
   * @static
   * @param {SerializedBVH} data - Serialized BVH data.
   * @param {BufferGeometry} geometry - The geometry the BVH was originally built from.
   * @param {Object} [options]
   * @param {boolean} [options.setIndex=true] - If `true`, sets `geometry.index` from the
   *   serialized index buffer (creating one if none exists).
   * @returns {MeshBVH}
   */
  static deserialize(data, geometry, options = {}) {
    options = {
      setIndex: true,
      indirect: Boolean(data.indirectBuffer),
      ...options
    };
    const { index, roots, indirectBuffer } = data;
    if (!data.version) {
      console.warn(
        "MeshBVH.deserialize: Serialization format has been changed and will be fixed up. It is recommended to regenerate any stored serialized data."
      );
      fixupVersion0(roots);
    }
    const bvh = new _MeshBVH(geometry, { ...options, [SKIP_GENERATION]: true });
    bvh._roots = roots;
    bvh._indirectBuffer = indirectBuffer || null;
    if (options.setIndex) {
      const indexAttribute = geometry.getIndex();
      if (indexAttribute === null) {
        const newIndex = new BufferAttribute2(data.index, 1, false);
        geometry.setIndex(newIndex);
      } else if (indexAttribute.array !== index) {
        indexAttribute.array.set(index);
        indexAttribute.needsUpdate = true;
      }
    }
    return bvh;
    function fixupVersion0(roots2) {
      for (let rootIndex = 0; rootIndex < roots2.length; rootIndex++) {
        const root = roots2[rootIndex];
        const uint32Array = new Uint32Array(root);
        const uint16Array = new Uint16Array(root);
        for (let node = 0, l = root.byteLength / BYTES_PER_NODE; node < l; node++) {
          const node32Index = UINT32_PER_NODE * node;
          const node16Index = 2 * node32Index;
          if (!IS_LEAF(node16Index, uint16Array)) {
            uint32Array[node32Index + 6] = uint32Array[node32Index + 6] / UINT32_PER_NODE - node;
          }
        }
      }
    }
  }
  get primitiveStride() {
    return 3;
  }
  /**
   * Helper function for use when `indirect` is set to true. This function takes a triangle
   * index in the BVH layout and returns the associated triangle index in the geometry index
   * buffer or position attribute.
   * @type {function(number): number}
   * @readonly
   */
  get resolveTriangleIndex() {
    return this.resolvePrimitiveIndex;
  }
  constructor(geometry, options = {}) {
    if (options.maxLeafTris) {
      console.warn('MeshBVH: "maxLeafTris" option has been deprecated. Use "targetLeafSize", instead.');
      options = {
        ...options,
        targetLeafSize: options.maxLeafTris
      };
    }
    super(geometry, options);
  }
  /**
   * Adjusts all triangle offsets stored in the BVH by the given offset. This is useful when the
   * triangle data has been compacted or shifted in the geometry buffers (e.g. in `BatchedMesh`
   * when geometries are compacted using the 'optimize' function or constructing a 'merged' BVH).
   * This function only adjusts the BVH to point to different triangles in the geometry. The
   * geometry's index buffer and/or position attributes must be updated separately to match.
   *
   * @param {number} offset
   * @returns {void}
   */
  // implement abstract methods from BVH base class
  shiftTriangleOffsets(offset) {
    return super.shiftPrimitiveOffsets(offset);
  }
  // write primitive bounds to the buffer - used only for validateBounds at the moment
  writePrimitiveBounds(i, targetBuffer, baseIndex) {
    const geometry = this.geometry;
    const indirectBuffer = this._indirectBuffer;
    const posAttr = geometry.attributes.position;
    const index = geometry.index ? geometry.index.array : null;
    const tri = indirectBuffer ? indirectBuffer[i] : i;
    const tri3 = tri * 3;
    let ai = tri3 + 0;
    let bi = tri3 + 1;
    let ci = tri3 + 2;
    if (index) {
      ai = index[ai];
      bi = index[bi];
      ci = index[ci];
    }
    for (let el = 0; el < 3; el++) {
      const a = posAttr[_getters[el]](ai);
      const b = posAttr[_getters[el]](bi);
      const c = posAttr[_getters[el]](ci);
      let min = a;
      if (b < min) min = b;
      if (c < min) min = c;
      let max = a;
      if (b > max) max = b;
      if (c > max) max = c;
      targetBuffer[baseIndex + el] = min;
      targetBuffer[baseIndex + el + 3] = max;
    }
    return targetBuffer;
  }
  // precomputes the bounding box for each triangle; required for quickly calculating tree splits.
  // result is an array of size count * 6 where triangle i maps to a
  // [x_center, x_delta, y_center, y_delta, z_center, z_delta] tuple starting at index (i - offset) * 6,
  // representing the center and half-extent in each dimension of triangle i
  computePrimitiveBounds(offset, count, targetBuffer) {
    const geometry = this.geometry;
    const indirectBuffer = this._indirectBuffer;
    const posAttr = geometry.attributes.position;
    const index = geometry.index ? geometry.index.array : null;
    const normalized = posAttr.normalized;
    if (offset < 0 || count + offset - targetBuffer.offset > targetBuffer.length / 6) {
      throw new Error("MeshBVH: compute triangle bounds range is invalid.");
    }
    const posArr = posAttr.array;
    const bufferOffset = posAttr.offset || 0;
    let stride = 3;
    if (posAttr.isInterleavedBufferAttribute) {
      stride = posAttr.data.stride;
    }
    const getters = ["getX", "getY", "getZ"];
    const writeOffset = targetBuffer.offset;
    for (let i = offset, l = offset + count; i < l; i++) {
      const tri = indirectBuffer ? indirectBuffer[i] : i;
      const tri3 = tri * 3;
      const boundsIndexOffset = (i - writeOffset) * 6;
      let ai = tri3 + 0;
      let bi = tri3 + 1;
      let ci = tri3 + 2;
      if (index) {
        ai = index[ai];
        bi = index[bi];
        ci = index[ci];
      }
      if (!normalized) {
        ai = ai * stride + bufferOffset;
        bi = bi * stride + bufferOffset;
        ci = ci * stride + bufferOffset;
      }
      for (let el = 0; el < 3; el++) {
        let a, b, c;
        if (normalized) {
          a = posAttr[getters[el]](ai);
          b = posAttr[getters[el]](bi);
          c = posAttr[getters[el]](ci);
        } else {
          a = posArr[ai + el];
          b = posArr[bi + el];
          c = posArr[ci + el];
        }
        let min = a;
        if (b < min) min = b;
        if (c < min) min = c;
        let max = a;
        if (b > max) max = b;
        if (c > max) max = c;
        const halfExtents = (max - min) / 2;
        const el2 = el * 2;
        targetBuffer[boundsIndexOffset + el2 + 0] = min + halfExtents;
        targetBuffer[boundsIndexOffset + el2 + 1] = halfExtents + (Math.abs(min) + halfExtents) * FLOAT32_EPSILON;
      }
    }
    return targetBuffer;
  }
  /**
   * A convenience function for performing a raycast based on a mesh. Results are formed like
   * three.js raycast results in world frame.
   *
   * @param {Object3D} object
   * @param {Raycaster} raycaster
   * @param {Array<Intersection>} [intersects=[]]
   * @returns {Array<Intersection>}
   */
  raycastObject3D(object, raycaster, intersects = []) {
    const { material } = object;
    if (material === void 0) {
      return;
    }
    _inverseMatrix.copy(object.matrixWorld).invert();
    _ray.copy(raycaster.ray).applyMatrix4(_inverseMatrix);
    _worldScale.setFromMatrixScale(object.matrixWorld);
    _direction.copy(_ray.direction).multiply(_worldScale);
    const scaleFactor = _direction.length();
    const near = raycaster.near / scaleFactor;
    const far = raycaster.far / scaleFactor;
    if (raycaster.firstHitOnly === true) {
      let hit = this.raycastFirst(_ray, material, near, far);
      hit = convertRaycastIntersect(hit, object, raycaster);
      if (hit) {
        intersects.push(hit);
      }
    } else {
      const hits = this.raycast(_ray, material, near, far);
      for (let i = 0, l = hits.length; i < l; i++) {
        const hit = convertRaycastIntersect(hits[i], object, raycaster);
        if (hit) {
          intersects.push(hit);
        }
      }
    }
    return intersects;
  }
  /**
   * Refit the node bounds to the current triangle positions. This is quicker than regenerating
   * a new BVH but will not be optimal after significant changes to the vertices. `nodeIndices`
   * is a set of node indices (provided by the `shapecast` function) that need to be refit
   * including all internal nodes.
   *
   * @param {Set<number>|Array<number>|null} [nodeIndices=null]
   */
  refit(nodeIndices = null) {
    const refitFunc = this.indirect ? refit_indirect : refit;
    return refitFunc(this, nodeIndices);
  }
  /* Core Cast Functions */
  /**
   * Returns all raycast triangle hits in unsorted order. It is expected that `ray` is in the
   * frame of the BVH already. Likewise the returned results are also provided in the local
   * frame of the BVH. The `side` identifier is used to determine the side to check when
   * raycasting or a material with the given side field can be passed. If an array of materials
   * is provided then it is expected that the geometry has groups and the appropriate material
   * side is used per group.
   *
   * Note that unlike three.js' Raycaster results the points and distances in the intersections
   * returned from this function are relative to the local frame of the MeshBVH. When using the
   * `acceleratedRaycast` function as an override for `Mesh.raycast` they are transformed into
   * world space to be consistent with three's results.
   *
   * @param {Ray} ray
   * @param {number|Material|Array<Material>} [materialOrSide=FrontSide]
   * @param {number} [near=0]
   * @param {number} [far=Infinity]
   * @returns {Array<Intersection>}
   */
  raycast(ray, materialOrSide = FrontSide, near = 0, far = Infinity) {
    const roots = this._roots;
    const intersects = [];
    const raycastFunc = this.indirect ? raycast_indirect : raycast;
    for (let i = 0, l = roots.length; i < l; i++) {
      raycastFunc(this, i, materialOrSide, ray, intersects, near, far);
    }
    return intersects;
  }
  /**
   * Returns the first raycast hit in the model. This is typically much faster than returning
   * all hits. See `raycast` for information on the side and material options as well as the
   * frame of the returned intersections.
   *
   * @param {Ray} ray
   * @param {number|Material|Array<Material>} [materialOrSide=FrontSide]
   * @param {number} [near=0]
   * @param {number} [far=Infinity]
   * @returns {Intersection|null}
   */
  raycastFirst(ray, materialOrSide = FrontSide, near = 0, far = Infinity) {
    const roots = this._roots;
    let closestResult = null;
    const raycastFirstFunc = this.indirect ? raycastFirst_indirect : raycastFirst;
    for (let i = 0, l = roots.length; i < l; i++) {
      const result = raycastFirstFunc(this, i, materialOrSide, ray, near, far);
      if (result != null && (closestResult == null || result.distance < closestResult.distance)) {
        closestResult = result;
      }
    }
    return closestResult;
  }
  /**
   * Returns whether or not the mesh intersects the given geometry.
   *
   * The `geometryToBvh` parameter is the transform of the geometry in the BVH's local frame.
   *
   * Performance improves considerably if the provided geometry also has a `boundsTree`.
   *
   * @param {BufferGeometry} otherGeometry
   * @param {Matrix4} geometryToBvh - Transform of `otherGeometry` into the local space of
   *   this BVH.
   * @returns {boolean}
   */
  intersectsGeometry(otherGeometry, geomToMesh) {
    let result = false;
    const roots = this._roots;
    const intersectsGeometryFunc = this.indirect ? intersectsGeometry_indirect : intersectsGeometry;
    for (let i = 0, l = roots.length; i < l; i++) {
      result = intersectsGeometryFunc(this, i, otherGeometry, geomToMesh);
      if (result) {
        break;
      }
    }
    return result;
  }
  /**
   * A generalized cast function that can be used to implement intersection logic for custom
   * shapes. This is used internally for `intersectsBox`, `intersectsSphere`, and more. The
   * function returns as soon as a triangle has been reported as intersected and returns `true`
   * if a triangle has been intersected.
   *
   * @param {Object} callbacks
   * @param {IntersectsBoundsCallback} callbacks.intersectsBounds
   * @param {IntersectsTriangleCallback} [callbacks.intersectsTriangle]
   * @param {IntersectsRangeCallback} [callbacks.intersectsRange]
   * @param {BoundsTraverseOrderCallback} [callbacks.boundsTraverseOrder]
   * @returns {boolean}
   */
  shapecast(callbacks) {
    const triangle4 = ExtendedTrianglePool.getPrimitive();
    const result = super.shapecast(
      {
        ...callbacks,
        intersectsPrimitive: callbacks.intersectsTriangle,
        scratchPrimitive: triangle4,
        // TODO: is the performance significant enough for the added complexity here?
        // can we just use one function?
        iterate: this.indirect ? iterateOverTriangles_indirect : iterateOverTriangles
      }
    );
    ExtendedTrianglePool.releasePrimitive(triangle4);
    return result;
  }
  /**
   * A generalized cast function that traverses two BVH structures simultaneously to perform
   * intersection tests between them. This is used internally by `intersectsGeometry`. The
   * function returns `true` as soon as a triangle pair has been reported as intersected by
   * the callbacks.
   *
   * `matrixToLocal` is a Matrix4 that transforms `otherBvh` into the local space of this BVH.
   * The other BVH's triangles are transformed by this matrix before intersection tests.
   *
   * @param {MeshBVH} otherBvh
   * @param {Matrix4} matrixToLocal - Transforms `otherBvh` into the local space of this BVH.
   * @param {Object} callbacks
   * @param {IntersectsRangesCallback} [callbacks.intersectsRanges]
   * @param {IntersectsTrianglesCallback} [callbacks.intersectsTriangles]
   * @returns {boolean}
   */
  bvhcast(otherBvh, matrixToLocal, callbacks) {
    let {
      intersectsRanges,
      intersectsTriangles
    } = callbacks;
    const triangle1 = ExtendedTrianglePool.getPrimitive();
    const indexAttr1 = this.geometry.index;
    const positionAttr1 = this.geometry.attributes.position;
    const assignTriangle1 = this.indirect ? (i1) => {
      const ti = this.resolveTriangleIndex(i1);
      setTriangle(triangle1, ti * 3, indexAttr1, positionAttr1);
    } : (i1) => {
      setTriangle(triangle1, i1 * 3, indexAttr1, positionAttr1);
    };
    const triangle23 = ExtendedTrianglePool.getPrimitive();
    const indexAttr2 = otherBvh.geometry.index;
    const positionAttr2 = otherBvh.geometry.attributes.position;
    const assignTriangle2 = otherBvh.indirect ? (i2) => {
      const ti2 = otherBvh.resolveTriangleIndex(i2);
      setTriangle(triangle23, ti2 * 3, indexAttr2, positionAttr2);
    } : (i2) => {
      setTriangle(triangle23, i2 * 3, indexAttr2, positionAttr2);
    };
    if (intersectsTriangles) {
      if (!(otherBvh instanceof _MeshBVH)) {
        throw new Error('MeshBVH: "intersectsTriangles" callback can only be used with another MeshBVH.');
      }
      const iterateOverDoubleTriangles = (offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2) => {
        for (let i2 = offset2, l2 = offset2 + count2; i2 < l2; i2++) {
          assignTriangle2(i2);
          triangle23.a.applyMatrix4(matrixToLocal);
          triangle23.b.applyMatrix4(matrixToLocal);
          triangle23.c.applyMatrix4(matrixToLocal);
          triangle23.needsUpdate = true;
          for (let i1 = offset1, l1 = offset1 + count1; i1 < l1; i1++) {
            assignTriangle1(i1);
            triangle1.needsUpdate = true;
            if (intersectsTriangles(triangle1, triangle23, i1, i2, depth1, nodeIndex1, depth2, nodeIndex2)) {
              return true;
            }
          }
        }
        return false;
      };
      if (intersectsRanges) {
        const originalIntersectsRanges = intersectsRanges;
        intersectsRanges = function(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2) {
          if (!originalIntersectsRanges(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2)) {
            return iterateOverDoubleTriangles(offset1, count1, offset2, count2, depth1, nodeIndex1, depth2, nodeIndex2);
          }
          return true;
        };
      } else {
        intersectsRanges = iterateOverDoubleTriangles;
      }
    }
    return super.bvhcast(otherBvh, matrixToLocal, { intersectsRanges });
  }
  /* Derived Cast Functions */
  /**
   * Returns whether or not the mesh intersects the given box.
   *
   * The `boxToBvh` parameter is the transform of the box in the meshes frame.
   *
   * @param {Box3} box
   * @param {Matrix4} boxToBvh - Transform of the box in the local space of this BVH.
   * @returns {boolean}
   */
  intersectsBox(box, boxToMesh) {
    _obb.set(box.min, box.max, boxToMesh);
    _obb.needsUpdate = true;
    return this.shapecast(
      {
        intersectsBounds: (box2) => _obb.intersectsBox(box2),
        intersectsTriangle: (tri) => _obb.intersectsTriangle(tri)
      }
    );
  }
  /**
   * Returns whether or not the mesh intersects the given sphere.
   *
   * @param {Sphere} sphere
   * @returns {boolean}
   */
  intersectsSphere(sphere) {
    return this.shapecast(
      {
        intersectsBounds: (box) => sphere.intersectsBox(box),
        intersectsTriangle: (tri) => tri.intersectsSphere(sphere)
      }
    );
  }
  /**
   * Computes the closest distance from the geometry to the mesh and puts the closest point on
   * the mesh in `target1` (in the frame of the BVH) and the closest point on the other
   * geometry in `target2` (in the geometry frame). If `target1` is not provided a new Object
   * is created and returned from the function.
   *
   * The `geometryToBvh` parameter is the transform of the geometry in the BVH's local frame.
   *
   * If a point is found that is closer than `minThreshold` then the function will return that
   * result early. Any triangles or points outside of `maxThreshold` are ignored. If no point
   * is found within the min / max thresholds then `null` is returned and the target objects
   * are not modified.
   *
   * The returned faceIndex in `target1` and `target2` can be used with the standalone function
   * `getTriangleHitPointInfo` to obtain more information like UV coordinates, triangle normal
   * and materialIndex.
   *
   * @note This function can be very slow if `geometry` does not have a `geometry.boundsTree`
   * computed.
   *
   * @param {BufferGeometry} otherGeometry
   * @param {Matrix4} geometryToBvh - Transform of `otherGeometry` into the local space of
   *   this BVH.
   * @param {HitPointInfo} [target1={}]
   * @param {HitPointInfo} [target2={}]
   * @param {number} [minThreshold=0]
   * @param {number} [maxThreshold=Infinity]
   * @returns {HitPointInfo|null}
   */
  closestPointToGeometry(otherGeometry, geometryToBvh, target1 = {}, target2 = {}, minThreshold = 0, maxThreshold = Infinity) {
    const closestPointToGeometryFunc = this.indirect ? closestPointToGeometry_indirect : closestPointToGeometry;
    return closestPointToGeometryFunc(
      this,
      otherGeometry,
      geometryToBvh,
      target1,
      target2,
      minThreshold,
      maxThreshold
    );
  }
  /**
   * Computes the closest distance from the point to the mesh and gives additional information
   * in `target`. The target can be left undefined to default to a new object which is
   * ultimately returned by the function.
   *
   * If a point is found that is closer than `minThreshold` then the function will return that
   * result early. Any triangles or points outside of `maxThreshold` are ignored. If no point
   * is found within the min / max thresholds then `null` is returned and the `target` object
   * is not modified.
   *
   * The returned faceIndex can be used with the standalone function `getTriangleHitPointInfo`
   * to obtain more information like UV coordinates, triangle normal and materialIndex.
   *
   * @param {Vector3} point
   * @param {HitPointInfo} [target={}]
   * @param {number} [minThreshold=0]
   * @param {number} [maxThreshold=Infinity]
   * @returns {HitPointInfo|null}
   */
  closestPointToPoint(point, target = {}, minThreshold = 0, maxThreshold = Infinity) {
    return closestPointToPoint(
      this,
      point,
      target,
      minThreshold,
      maxThreshold
    );
  }
};

// ../home/sandbox/node_modules/three-mesh-bvh/src/utils/ExtensionUtilities.js
import { Mesh, Points, Line, LineLoop, LineSegments, Sphere, BatchedMesh, REVISION as REVISION2 } from "three";
var IS_REVISION_166 = parseInt(REVISION2) >= 166;
var _raycastFunctions = {
  "Mesh": Mesh.prototype.raycast,
  "Line": Line.prototype.raycast,
  "LineSegments": LineSegments.prototype.raycast,
  "LineLoop": LineLoop.prototype.raycast,
  "Points": Points.prototype.raycast,
  "BatchedMesh": BatchedMesh.prototype.raycast
};
var _mesh = /* @__PURE__ */ new Mesh();
var _batchIntersects = [];
function acceleratedRaycast(raycaster, intersects) {
  if (this.isBatchedMesh) {
    acceleratedBatchedMeshRaycast.call(this, raycaster, intersects);
  } else {
    const { geometry } = this;
    if (geometry.boundsTree) {
      geometry.boundsTree.raycastObject3D(this, raycaster, intersects);
    } else {
      let raycastFunction;
      if (this instanceof Mesh) {
        raycastFunction = _raycastFunctions.Mesh;
      } else if (this instanceof LineSegments) {
        raycastFunction = _raycastFunctions.LineSegments;
      } else if (this instanceof LineLoop) {
        raycastFunction = _raycastFunctions.LineLoop;
      } else if (this instanceof Line) {
        raycastFunction = _raycastFunctions.Line;
      } else if (this instanceof Points) {
        raycastFunction = _raycastFunctions.Points;
      } else {
        throw new Error("BVH: Fallback raycast function not found.");
      }
      raycastFunction.call(this, raycaster, intersects);
    }
  }
}
function acceleratedBatchedMeshRaycast(raycaster, intersects) {
  if (this.boundsTrees) {
    const boundsTrees = this.boundsTrees;
    const drawInfo = this._drawInfo || this._instanceInfo;
    const drawRanges = this._drawRanges || this._geometryInfo;
    const matrixWorld = this.matrixWorld;
    _mesh.material = this.material;
    _mesh.geometry = this.geometry;
    const oldBoundsTree = _mesh.geometry.boundsTree;
    const oldDrawRange = _mesh.geometry.drawRange;
    if (_mesh.geometry.boundingSphere === null) {
      _mesh.geometry.boundingSphere = new Sphere();
    }
    for (let i = 0, l = drawInfo.length; i < l; i++) {
      if (!this.getVisibleAt(i)) {
        continue;
      }
      const geometryId = drawInfo[i].geometryIndex;
      _mesh.geometry.boundsTree = boundsTrees[geometryId];
      this.getMatrixAt(i, _mesh.matrixWorld).premultiply(matrixWorld);
      if (!_mesh.geometry.boundsTree) {
        this.getBoundingBoxAt(geometryId, _mesh.geometry.boundingBox);
        this.getBoundingSphereAt(geometryId, _mesh.geometry.boundingSphere);
        const drawRange = drawRanges[geometryId];
        _mesh.geometry.setDrawRange(drawRange.start, drawRange.count);
      }
      _mesh.raycast(raycaster, _batchIntersects);
      for (let j = 0, l2 = _batchIntersects.length; j < l2; j++) {
        const intersect = _batchIntersects[j];
        intersect.object = this;
        intersect.batchId = i;
        intersects.push(intersect);
      }
      _batchIntersects.length = 0;
    }
    _mesh.geometry.boundsTree = oldBoundsTree;
    _mesh.geometry.drawRange = oldDrawRange;
    _mesh.material = null;
    _mesh.geometry = null;
  } else {
    _raycastFunctions.BatchedMesh.call(this, raycaster, intersects);
  }
}
function computeBoundsTree(options = {}) {
  const { type = MeshBVH } = options;
  this.boundsTree = new type(this, options);
  return this.boundsTree;
}
function disposeBoundsTree() {
  this.boundsTree = null;
}

// src/audio.ts
var SFX_URLS = {
  possess: "assets/audio/sfx_possess.wav",
  exit: "assets/audio/sfx_exit.wav",
  step_fox: "assets/audio/sfx_step_fox.wav",
  step_human: "assets/audio/sfx_step_human.wav",
  step_stoneback: "assets/audio/sfx_step_stoneback.wav",
  fox_ability: "assets/audio/sfx_fox_ability.wav",
  rune_gate: "assets/audio/sfx_rune_gate.wav",
  smash: "assets/audio/sfx_smash.wav",
  awakening: "assets/audio/sfx_awakening.wav",
  ui_click: "assets/audio/sfx_ui_click.wav"
};
var AudioSystem = class {
  ctx = null;
  masterGain = null;
  sfxGain = null;
  ambGain = null;
  buffers = /* @__PURE__ */ new Map();
  ambSource = null;
  bgmEl = null;
  unlocked = false;
  loadingStarted = false;
  settings;
  constructor(settings) {
    this.settings = { ...settings };
  }
  unlock() {
    if (this.unlocked) {
      if (this.ctx && this.ctx.state === "suspended") {
        void this.ctx.resume();
      }
      if (this.bgmEl && this.bgmEl.paused && !this.settings.muted) {
        void this.bgmEl.play().catch(() => {
        });
      }
      return;
    }
    try {
      const AC = window.AudioContext || window.webkitAudioContext;
      this.ctx = new AC();
      this.masterGain = this.ctx.createGain();
      this.sfxGain = this.ctx.createGain();
      this.ambGain = this.ctx.createGain();
      this.sfxGain.connect(this.masterGain);
      this.ambGain.connect(this.masterGain);
      this.masterGain.connect(this.ctx.destination);
      this.unlocked = true;
      this.applySettings(this.settings);
      if (!this.loadingStarted) {
        this.loadingStarted = true;
        void this.preloadAll();
      }
      this.bgmEl = new Audio("assets/audio/bgm_valley.mp3");
      this.bgmEl.loop = true;
      this.bgmEl.volume = this.computeMusicVol();
      void this.bgmEl.play().catch(() => {
      });
    } catch {
    }
  }
  async preloadAll() {
    if (!this.ctx) return;
    const entries = [
      ...Object.entries(SFX_URLS),
      ["amb_forest", "assets/audio/amb_forest.wav"]
    ];
    await Promise.all(
      entries.map(async ([key, url]) => {
        try {
          const resp = await fetch(url);
          if (!resp.ok) return;
          const arr = await resp.arrayBuffer();
          if (!this.ctx) return;
          const decoded = await this.ctx.decodeAudioData(arr);
          this.buffers.set(key, decoded);
          if (key === "amb_forest") {
            this.startAmbienceLoop();
          }
        } catch {
        }
      })
    );
  }
  startAmbienceLoop() {
    if (!this.ctx || !this.ambGain || this.ambSource) return;
    const buf = this.buffers.get("amb_forest");
    if (!buf) return;
    const src = this.ctx.createBufferSource();
    src.buffer = buf;
    src.loop = true;
    src.connect(this.ambGain);
    src.start(0);
    this.ambSource = src;
  }
  computeMusicVol() {
    if (this.settings.muted) return 0;
    return Math.max(0, Math.min(1, this.settings.masterVolume * this.settings.musicVolume * 0.55));
  }
  applySettings(settings) {
    this.settings = { ...settings };
    const m = settings.muted ? 0 : settings.masterVolume;
    if (this.masterGain && this.ctx) {
      this.masterGain.gain.setTargetAtTime(m, this.ctx.currentTime, 0.04);
    }
    if (this.sfxGain && this.ctx) {
      this.sfxGain.gain.setTargetAtTime(settings.sfxVolume, this.ctx.currentTime, 0.04);
    }
    if (this.ambGain && this.ctx) {
      this.ambGain.gain.setTargetAtTime(settings.sfxVolume * 0.42, this.ctx.currentTime, 0.04);
    }
    if (this.bgmEl) {
      this.bgmEl.volume = this.computeMusicVol();
    }
  }
  play(key, volume = 1, playbackRate = 1) {
    if (!this.ctx || !this.sfxGain || this.settings.muted) return;
    const buf = this.buffers.get(key);
    if (!buf) return;
    try {
      const src = this.ctx.createBufferSource();
      src.buffer = buf;
      src.playbackRate.value = playbackRate;
      const gain = this.ctx.createGain();
      gain.gain.value = volume;
      src.connect(gain);
      gain.connect(this.sfxGain);
      src.start(0);
    } catch {
    }
  }
  playFootstep(body, sprinting) {
    if (body === "echo") return;
    const jitter = 0.92 + Math.random() * 0.16;
    if (body === "fox") {
      this.play("step_fox", sprinting ? 0.52 : 0.36, jitter * (sprinting ? 1.12 : 1));
    } else if (body === "human") {
      this.play("step_human", sprinting ? 0.62 : 0.45, jitter);
    } else if (body === "stoneback") {
      this.play("step_stoneback", sprinting ? 0.95 : 0.78, jitter * 0.95);
    }
  }
};

// src/bodies.ts
import * as THREE from "three";
var BODY_CONFIGS = {
  echo: {
    id: "echo",
    name: "The Echo",
    speciesTag: "Spiritual Form",
    moveSpeed: 7.2,
    sprintSpeed: 11.2,
    accel: 18,
    turnSpeed: 12,
    jumpVelocity: 6.5,
    gravity: 11,
    radius: 0.42,
    height: 1.45,
    canFloat: true,
    cameraDistance: 4.8,
    cameraMinDist: 2.8,
    cameraMaxDist: 8,
    cameraHeight: 1.5,
    cameraFov: 60,
    stepInterval: 0.5,
    abilityName: "Spirit Pulse",
    abilityDesc: "Sense nearby living vessels",
    abilityCooldown: 2.5,
    iconSvg: `<svg viewBox="0 0 32 32"><polygon points="16,3 25,16 16,29 7,16"/><circle cx="16" cy="16" r="4" fill="currentColor"/></svg>`
  },
  fox: {
    id: "fox",
    name: "Wild Fox",
    speciesTag: "Agile Animal Vessel",
    moveSpeed: 8.6,
    sprintSpeed: 13.8,
    accel: 26,
    turnSpeed: 14,
    jumpVelocity: 9.8,
    gravity: 21,
    radius: 0.36,
    height: 0.85,
    canFloat: false,
    cameraDistance: 4.4,
    cameraMinDist: 2.6,
    cameraMaxDist: 7.5,
    cameraHeight: 1.15,
    cameraFov: 64,
    stepInterval: 0.24,
    abilityName: "Scent Vision & Dash",
    abilityDesc: "Reveal hidden trails & lunge forward",
    abilityCooldown: 2.2,
    iconSvg: `<svg viewBox="0 0 32 32"><path d="M6 7 L12 13 L20 13 L26 7 L24 20 L16 26 L8 20 Z"/><circle cx="12" cy="18" r="1.2" fill="currentColor"/><circle cx="20" cy="18" r="1.2" fill="currentColor"/></svg>`
  },
  human: {
    id: "human",
    name: "Human Scout",
    speciesTag: "Explorer Vessel",
    moveSpeed: 5.4,
    sprintSpeed: 8.6,
    accel: 16,
    turnSpeed: 10,
    jumpVelocity: 7.8,
    gravity: 20,
    radius: 0.44,
    height: 1.8,
    canFloat: false,
    cameraDistance: 5.8,
    cameraMinDist: 3.4,
    cameraMaxDist: 9.5,
    cameraHeight: 1.75,
    cameraFov: 58,
    stepInterval: 0.38,
    abilityName: "Ancient Resonance",
    abilityDesc: "Operate runes, switches & mechanisms",
    abilityCooldown: 1.2,
    iconSvg: `<svg viewBox="0 0 32 32"><circle cx="16" cy="8" r="4"/><path d="M9 28 L11 16 L21 16 L23 28"/><line x1="11" y1="18" x2="6" y2="24"/><line x1="21" y1="18" x2="26" y2="24"/></svg>`
  },
  stoneback: {
    id: "stoneback",
    name: "Ancient Stoneback",
    speciesTag: "Mythical Guardian Vessel",
    moveSpeed: 3.9,
    sprintSpeed: 5.8,
    accel: 7.5,
    turnSpeed: 4.5,
    jumpVelocity: 5.4,
    gravity: 24,
    radius: 1.05,
    height: 2.45,
    canFloat: false,
    cameraDistance: 8.8,
    cameraMinDist: 5.5,
    cameraMaxDist: 13.5,
    cameraHeight: 2.55,
    cameraFov: 62,
    stepInterval: 0.56,
    abilityName: "Seismic Smash",
    abilityDesc: "Shatter cracked stone & shake the earth",
    abilityCooldown: 1.8,
    iconSvg: `<svg viewBox="0 0 32 32"><polygon points="6,24 9,10 16,6 23,10 26,24"/><path d="M12 16 L16 12 L20 16 L16 21 Z" fill="currentColor"/></svg>`
  }
};
var EchoVisual = class {
  group = new THREE.Group();
  core;
  outerShell;
  ring1;
  ring2;
  light;
  trailPoints;
  trailPositions;
  trailCount = 26;
  history = [];
  time = 0;
  constructor(scene) {
    const coreGeo = new THREE.IcosahedronGeometry(0.28, 3);
    const coreMat = new THREE.MeshStandardMaterial({
      color: 11993078,
      emissive: 6222559,
      emissiveIntensity: 2.2,
      roughness: 0.15,
      metalness: 0.1
    });
    this.core = new THREE.Mesh(coreGeo, coreMat);
    this.group.add(this.core);
    const shellGeo = new THREE.SphereGeometry(0.48, 16, 12);
    const shellMat = new THREE.MeshBasicMaterial({
      color: 6485988,
      transparent: true,
      opacity: 0.24,
      blending: THREE.AdditiveBlending,
      depthWrite: false
    });
    this.outerShell = new THREE.Mesh(shellGeo, shellMat);
    this.group.add(this.outerShell);
    const ringGeo = new THREE.TorusGeometry(0.56, 0.018, 8, 32);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 16245660,
      transparent: true,
      opacity: 0.65,
      blending: THREE.AdditiveBlending,
      depthWrite: false
    });
    this.ring1 = new THREE.Mesh(ringGeo, ringMat);
    this.ring2 = new THREE.Mesh(ringGeo, ringMat.clone());
    this.ring2.scale.setScalar(0.82);
    this.group.add(this.ring1, this.ring2);
    this.light = new THREE.PointLight(6747619, 3.2, 10, 1.6);
    this.group.add(this.light);
    this.trailPositions = new Float32Array(this.trailCount * 3);
    for (let i = 0; i < this.trailCount; i++) {
      this.history.push(new THREE.Vector3(0, 2, 42));
    }
    const tGeo = new THREE.BufferGeometry();
    tGeo.setAttribute("position", new THREE.BufferAttribute(this.trailPositions, 3));
    const tMat = new THREE.PointsMaterial({
      color: 8454126,
      size: 0.22,
      transparent: true,
      opacity: 0.72,
      blending: THREE.AdditiveBlending,
      depthWrite: false
    });
    this.trailPoints = new THREE.Points(tGeo, tMat);
    this.trailPoints.frustumCulled = false;
    scene.add(this.group);
    scene.add(this.trailPoints);
  }
  setVisible(visible) {
    this.group.visible = visible;
    this.trailPoints.visible = visible;
  }
  snapTrail(pos) {
    for (let i = 0; i < this.trailCount; i++) {
      this.history[i].copy(pos);
    }
  }
  update(dt, worldPos, intensity = 1) {
    this.time += dt;
    this.group.position.copy(worldPos);
    const bob = Math.sin(this.time * 3.1) * 0.11;
    this.core.position.y = bob;
    this.outerShell.position.y = bob;
    this.ring1.position.y = bob;
    this.ring2.position.y = bob;
    const pulse = (1 + Math.sin(this.time * 4.5) * 0.08) * intensity;
    this.core.scale.setScalar(pulse);
    this.outerShell.scale.setScalar(pulse * 1.05);
    this.ring1.rotation.set(this.time * 1.4, this.time * 1.9, 0.4);
    this.ring2.rotation.set(-this.time * 1.7, this.time * 1.2, 1.2);
    this.light.intensity = 3.2 * intensity;
    for (let i = this.trailCount - 1; i > 0; i--) {
      this.history[i].lerp(this.history[i - 1], Math.min(1, dt * 16));
    }
    this.history[0].set(worldPos.x, worldPos.y + bob, worldPos.z);
    for (let i = 0; i < this.trailCount; i++) {
      const p = this.history[i];
      const swirl = i / this.trailCount * 0.22;
      this.trailPositions[i * 3] = p.x + Math.sin(this.time * 4 + i * 0.7) * swirl;
      this.trailPositions[i * 3 + 1] = p.y + Math.cos(this.time * 3.5 + i * 0.6) * swirl * 0.5;
      this.trailPositions[i * 3 + 2] = p.z + Math.cos(this.time * 4 + i * 0.7) * swirl;
    }
    this.trailPoints.geometry.attributes.position.needsUpdate = true;
  }
};
var HostEntity = class {
  species;
  config;
  root = new THREE.Group();
  position = new THREE.Vector3();
  velocity = new THREE.Vector3();
  yaw = 0;
  grounded = true;
  isPossessed = false;
  // Animation state
  joints = {};
  animPhase = 0;
  idleTime = 0;
  abilityTimer = 0;
  landSquash = 0;
  eyeGlowTimer = 0;
  eyeMaterials = [];
  // Target selection halo ring (visible when in range & targeted)
  targetRing;
  auraLight;
  // Autonomous AI patrol state
  homePos = new THREE.Vector3();
  patrolTarget = new THREE.Vector3();
  patrolWait = 1.5;
  constructor(species, spawnPos) {
    this.species = species;
    this.config = BODY_CONFIGS[species];
    this.position.copy(spawnPos);
    this.homePos.copy(spawnPos);
    this.patrolTarget.copy(spawnPos);
    this.root.position.copy(spawnPos);
    const ringRadius = this.config.radius * 1.55 + 0.35;
    const ringGeo = new THREE.RingGeometry(ringRadius * 0.82, ringRadius, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 6222559,
      transparent: true,
      opacity: 0,
      side: THREE.DoubleSide,
      blending: THREE.AdditiveBlending,
      depthWrite: false
    });
    this.targetRing = new THREE.Mesh(ringGeo, ringMat);
    this.targetRing.position.y = 0.08;
    this.root.add(this.targetRing);
    this.auraLight = new THREE.PointLight(6222559, 0, 7, 1.8);
    this.auraLight.position.y = this.config.height * 0.65;
    this.root.add(this.auraLight);
  }
  async loadModel(loader) {
    const fileMap = {
      fox: "assets/models/fox.glb",
      human: "assets/models/human_scout.glb",
      stoneback: "assets/models/stoneback.glb"
    };
    const gltf = await loader.loadAsync(fileMap[this.species]);
    const model = gltf.scene;
    const box = new THREE.Box3().setFromObject(model);
    if (Number.isFinite(box.min.y)) {
      model.position.y -= box.min.y;
    }
    model.traverse((child) => {
      if (child.isMesh) {
        const mesh = child;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        if (mesh.name === "eye_l" || mesh.name === "eye_r") {
          if (mesh.material && mesh.material.isMeshStandardMaterial) {
            const cloned = mesh.material.clone();
            mesh.material = cloned;
            this.eyeMaterials.push(cloned);
          }
        }
      }
      const name = child.name;
      if (name === "body" || name === "hips" || name === "torso" || name === "head" || name === "tail" || name === "ear_l" || name === "ear_r" || name === "leg_fl" || name === "leg_fr" || name === "leg_bl" || name === "leg_br" || name === "arm_l" || name === "arm_r" || name === "leg_l" || name === "leg_r" || name === "eye_l" || name === "eye_r" || name === "rune_plates") {
        this.joints[name] = child;
      }
    });
    this.root.add(model);
  }
  setHome(pos) {
    this.homePos.copy(pos);
    this.patrolTarget.copy(pos);
  }
  triggerEyeGlow(duration = 2.2) {
    this.eyeGlowTimer = duration;
  }
  triggerAbilityAnim(duration = 0.75) {
    this.abilityTimer = duration;
  }
  triggerLanding() {
    this.landSquash = 1;
  }
  setTargeted(targeted, dt) {
    const mat = this.targetRing.material;
    const targetOpacity = targeted ? 0.78 : 0;
    mat.opacity += (targetOpacity - mat.opacity) * Math.min(1, dt * 10);
    if (targeted) {
      this.targetRing.rotation.z += dt * 1.4;
      const s = 1 + Math.sin(this.idleTime * 5) * 0.06;
      this.targetRing.scale.setScalar(s);
    }
  }
  updateAutonomousAI(dt, getTerrainHeight, resolveCollision) {
    if (this.isPossessed) return;
    this.patrolWait -= dt;
    const dx = this.patrolTarget.x - this.position.x;
    const dz = this.patrolTarget.z - this.position.z;
    const dist = Math.hypot(dx, dz);
    if (dist > 0.35 && this.patrolWait <= 0) {
      const patrolSpeed = this.species === "fox" ? 1.8 : this.species === "human" ? 1.15 : 0.75;
      const dirX = dx / dist;
      const dirZ = dz / dist;
      this.velocity.x = dirX * patrolSpeed;
      this.velocity.z = dirZ * patrolSpeed;
      this.position.x += this.velocity.x * dt;
      this.position.z += this.velocity.z * dt;
      resolveCollision(this.position, this.config.radius, this.config.height, false, false);
      this.position.y = getTerrainHeight(this.position.x, this.position.z);
      const targetYaw = Math.atan2(-dirX, -dirZ);
      let diff = targetYaw - this.yaw;
      while (diff > Math.PI) diff -= Math.PI * 2;
      while (diff < -Math.PI) diff += Math.PI * 2;
      this.yaw += diff * Math.min(1, dt * 5);
    } else {
      this.velocity.x *= 0.85;
      this.velocity.z *= 0.85;
      this.position.y = getTerrainHeight(this.position.x, this.position.z);
      if (this.patrolWait <= 0) {
        const wanderR = this.species === "fox" ? 4.2 : this.species === "human" ? 2.8 : 2.2;
        const ang = Math.random() * Math.PI * 2;
        const r = 0.8 + Math.random() * wanderR;
        this.patrolTarget.set(
          this.homePos.x + Math.cos(ang) * r,
          this.position.y,
          this.homePos.z + Math.sin(ang) * r
        );
        this.patrolWait = 2.4 + Math.random() * 3;
      }
    }
  }
  updateAnimation(dt, horizontalSpeed, sprinting) {
    this.idleTime += dt;
    this.root.position.copy(this.position);
    this.root.rotation.y = this.yaw;
    if (this.abilityTimer > 0) this.abilityTimer = Math.max(0, this.abilityTimer - dt);
    if (this.landSquash > 0) this.landSquash = Math.max(0, this.landSquash - dt * 4.5);
    if (this.eyeGlowTimer > 0) this.eyeGlowTimer = Math.max(0, this.eyeGlowTimer - dt);
    const glowStrength = this.eyeGlowTimer > 0 ? 3.5 : this.isPossessed ? 1.15 : 0.15;
    for (const mat of this.eyeMaterials) {
      mat.emissive.setHex(6222559);
      mat.emissiveIntensity = glowStrength;
    }
    const targetAura = this.eyeGlowTimer > 0 ? 4.5 : this.isPossessed ? 0.9 : 0;
    this.auraLight.intensity += (targetAura - this.auraLight.intensity) * Math.min(1, dt * 8);
    const speedRatio = Math.min(1.4, horizontalSpeed / Math.max(1, this.config.moveSpeed));
    const moving = horizontalSpeed > 0.25;
    if (moving) {
      const freq = this.species === "fox" ? 11.5 : this.species === "human" ? 8.2 : 5;
      this.animPhase += dt * freq * (sprinting ? 1.32 : Math.max(0.55, speedRatio));
    }
    const squashY = 1 - Math.sin(this.landSquash * Math.PI) * 0.12;
    const squashXZ = 1 + Math.sin(this.landSquash * Math.PI) * 0.07;
    this.root.scale.set(squashXZ, squashY, squashXZ);
    if (this.species === "fox") {
      this.animateFox(speedRatio, moving);
    } else if (this.species === "human") {
      this.animateHuman(speedRatio, moving);
    } else if (this.species === "stoneback") {
      this.animateStoneback(speedRatio, moving);
    }
  }
  animateFox(speedRatio, moving) {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const c = Math.cos(this.animPhase);
    const amp = moving ? 0.58 * Math.min(1.25, speedRatio) : 0;
    if (j.leg_fl) j.leg_fl.rotation.x = this.grounded ? s * amp : -0.65;
    if (j.leg_fr) j.leg_fr.rotation.x = this.grounded ? -s * amp : -0.55;
    if (j.leg_bl) j.leg_bl.rotation.x = this.grounded ? -s * amp : 0.65;
    if (j.leg_br) j.leg_br.rotation.x = this.grounded ? s * amp : 0.55;
    if (j.body) {
      j.body.rotation.x = moving ? c * 0.08 * speedRatio : Math.sin(this.idleTime * 2.2) * 0.02;
    }
    if (j.tail) {
      j.tail.rotation.y = Math.sin(this.idleTime * (moving ? 9 : 3.2)) * (moving ? 0.35 : 0.22);
      j.tail.rotation.x = moving ? -0.15 + Math.cos(this.animPhase) * 0.12 : 0.05;
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 1.4) * 0.16;
      j.head.rotation.x = this.abilityTimer > 0 ? -0.25 : 0;
    }
    if (j.ear_l) j.ear_l.rotation.z = Math.sin(this.idleTime * 3.7) * 0.08;
    if (j.ear_r) j.ear_r.rotation.z = -Math.sin(this.idleTime * 3.7 + 0.7) * 0.08;
  }
  animateHuman(speedRatio, moving) {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const amp = moving ? 0.55 * Math.min(1.25, speedRatio) : 0;
    if (j.leg_l) j.leg_l.rotation.x = this.grounded ? s * amp : -0.35;
    if (j.leg_r) j.leg_r.rotation.x = this.grounded ? -s * amp : 0.25;
    if (this.abilityTimer > 0) {
      const reach = Math.sin(this.abilityTimer / 0.75 * Math.PI);
      if (j.arm_r) j.arm_r.rotation.x = -1.35 * reach;
      if (j.arm_l) j.arm_l.rotation.x = -0.65 * reach;
    } else {
      if (j.arm_l) j.arm_l.rotation.x = this.grounded ? -s * amp * 0.85 : -0.55;
      if (j.arm_r) j.arm_r.rotation.x = this.grounded ? s * amp * 0.85 : -0.45;
    }
    if (j.torso) {
      j.torso.rotation.x = moving ? 0.08 * speedRatio : Math.sin(this.idleTime * 2) * 0.015;
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 1.1) * 0.12;
    }
  }
  animateStoneback(speedRatio, moving) {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const amp = moving ? 0.42 * Math.min(1.2, speedRatio) : 0;
    if (this.abilityTimer > 0) {
      const p = 1 - this.abilityTimer / 0.85;
      const slam = p < 0.45 ? -(p / 0.45) * 1.25 : -1.25 + (p - 0.45) / 0.55 * 1.75;
      if (j.arm_l) j.arm_l.rotation.x = slam;
      if (j.arm_r) j.arm_r.rotation.x = slam;
      if (j.body) j.body.rotation.x = p < 0.45 ? -0.25 * (p / 0.45) : 0.22 * ((p - 0.45) / 0.55);
    } else {
      if (j.arm_l) j.arm_l.rotation.x = s * amp;
      if (j.arm_r) j.arm_r.rotation.x = -s * amp;
      if (j.leg_l) j.leg_l.rotation.x = -s * amp * 0.85;
      if (j.leg_r) j.leg_r.rotation.x = s * amp * 0.85;
      if (j.body) {
        j.body.rotation.z = moving ? s * 0.06 : 0;
        j.body.rotation.x = Math.sin(this.idleTime * 1.5) * 0.025;
      }
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 0.9) * 0.1;
    }
  }
};

// src/platform.ts
var SAVE_KEY = "vessel_save_v1";
var SETTINGS_KEY = "vessel_settings_v1";
var memStore = /* @__PURE__ */ new Map();
var DEFAULT_SETTINGS = {
  masterVolume: 0.85,
  musicVolume: 0.55,
  sfxVolume: 0.85,
  sensitivity: 1,
  invertY: false,
  muted: false
};
var DEFAULT_POSITIONS = {
  echo: { x: 0, y: 1.8, z: 42 },
  fox: { x: 2.5, y: 0, z: 25 },
  human: { x: 14, y: 0, z: -15 },
  stoneback: { x: -3, y: 0, z: -38 }
};
function createDefaultSave() {
  return {
    schemaVersion: 1,
    stage: 1,
    activeBody: "echo",
    gateOpen: false,
    wallShattered: false,
    foxPassedTunnel: false,
    elapsedTime: 0,
    possessionsCount: 0,
    positions: {
      echo: { ...DEFAULT_POSITIONS.echo },
      fox: { ...DEFAULT_POSITIONS.fox },
      human: { ...DEFAULT_POSITIONS.human },
      stoneback: { ...DEFAULT_POSITIONS.stoneback }
    }
  };
}
async function storageGet(key) {
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      const val = await Promise.race([
        pf.get(key, void 0),
        new Promise((resolve) => setTimeout(() => resolve(null), 900))
      ]);
      return val ?? null;
    } catch {
      return null;
    }
  }
  try {
    const raw = window.localStorage.getItem(key);
    if (raw) return JSON.parse(raw);
  } catch {
  }
  return memStore.get(key) ?? null;
}
async function storageSet(key, value) {
  memStore.set(key, value);
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      await pf.set(key, value);
      return;
    } catch {
      return;
    }
  }
  try {
    window.localStorage.setItem(key, JSON.stringify(value));
  } catch {
  }
}
async function storageDelete(key) {
  memStore.delete(key);
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      await pf.delete(key);
      return;
    } catch {
      return;
    }
  }
  try {
    window.localStorage.removeItem(key);
  } catch {
  }
}
async function loadSettings() {
  const raw = await storageGet(SETTINGS_KEY);
  if (!raw || typeof raw !== "object") return { ...DEFAULT_SETTINGS };
  return {
    masterVolume: Number.isFinite(raw.masterVolume) ? Number(raw.masterVolume) : DEFAULT_SETTINGS.masterVolume,
    musicVolume: Number.isFinite(raw.musicVolume) ? Number(raw.musicVolume) : DEFAULT_SETTINGS.musicVolume,
    sfxVolume: Number.isFinite(raw.sfxVolume) ? Number(raw.sfxVolume) : DEFAULT_SETTINGS.sfxVolume,
    sensitivity: Number.isFinite(raw.sensitivity) ? Number(raw.sensitivity) : DEFAULT_SETTINGS.sensitivity,
    invertY: Boolean(raw.invertY),
    muted: Boolean(raw.muted)
  };
}
async function saveSettings(settings) {
  await storageSet(SETTINGS_KEY, settings);
}
async function loadSave() {
  const raw = await storageGet(SAVE_KEY);
  if (!raw || typeof raw !== "object") return null;
  const def = createDefaultSave();
  const stageNum = Number(raw.stage);
  const stage = stageNum >= 1 && stageNum <= 4 ? stageNum : 1;
  const activeBody = raw.activeBody === "echo" || raw.activeBody === "fox" || raw.activeBody === "human" || raw.activeBody === "stoneback" ? raw.activeBody : "echo";
  const pos = raw.positions ?? {};
  const safePos = (species) => {
    const p = pos[species];
    const d = DEFAULT_POSITIONS[species];
    return {
      x: p && Number.isFinite(p.x) ? p.x : d.x,
      y: p && Number.isFinite(p.y) ? p.y : d.y,
      z: p && Number.isFinite(p.z) ? p.z : d.z
    };
  };
  return {
    ...def,
    stage,
    activeBody,
    gateOpen: Boolean(raw.gateOpen),
    wallShattered: Boolean(raw.wallShattered),
    foxPassedTunnel: Boolean(raw.foxPassedTunnel),
    elapsedTime: Number.isFinite(raw.elapsedTime) ? Number(raw.elapsedTime) : 0,
    possessionsCount: Number.isFinite(raw.possessionsCount) ? Number(raw.possessionsCount) : 0,
    positions: {
      echo: safePos("echo"),
      fox: safePos("fox"),
      human: safePos("human"),
      stoneback: safePos("stoneback")
    }
  };
}
async function writeSave(data) {
  await storageSet(SAVE_KEY, data);
}
async function clearSave() {
  await storageDelete(SAVE_KEY);
}
function registerAutoSave(getSnapshot) {
  const pf = window.pillowfort?.storage;
  if (pf?.onAutoSave) {
    return pf.onAutoSave(
      () => {
        const snap = getSnapshot();
        if (!snap) return;
        return { [SAVE_KEY]: snap };
      },
      { intervalMs: 12e3 }
    );
  }
  return () => {
  };
}
function setTouchGamepadControls(active, onLook) {
  if (!active) {
    window.pillowfort?.gamepad?.setControls(null);
    return;
  }
  window.pillowfort?.gamepad?.setControls({
    dpad: "wasd",
    a: { label: "Jump", key: "Space" },
    b: { label: "Possess", key: "E" },
    x: { label: "Ability", key: "F" },
    y: { label: "Exit", key: "Q" },
    look: onLook,
    zoom: true
  });
}

// src/ui.ts
var STAGE_INFO = {
  1: { tag: "Stage I", text: "Possess the Wild Fox [E], use Scent Vision [F], and slip through the low rocky burrow." },
  2: { tag: "Stage II", text: "Possess the Human Scout [E] in the ruins and activate the Ancient Rune [F] to open the gate." },
  3: { tag: "Stage III", text: "Cross the bridge, possess the Stoneback [E], and smash the Cracked Stone Wall [F]." },
  4: { tag: "Stage IV", text: "Enter the Sanctuary of Echoes and awaken the Ancient Altar [F]." },
  5: { tag: "Awakened", text: "The First Awakening is complete." }
};
var COMPASS_POINTS = [
  { label: "N", angle: 0, cardinal: true },
  { label: "NE", angle: Math.PI * 0.25, cardinal: false },
  { label: "E", angle: Math.PI * 0.5, cardinal: true },
  { label: "SE", angle: Math.PI * 0.75, cardinal: false },
  { label: "S", angle: Math.PI, cardinal: true },
  { label: "SW", angle: -Math.PI * 0.75, cardinal: false },
  { label: "W", angle: -Math.PI * 0.5, cardinal: true },
  { label: "NW", angle: -Math.PI * 0.25, cardinal: false }
];
var GameUI = class {
  mainMenu = document.getElementById("main-menu");
  hud = document.getElementById("hud");
  screenAura = document.getElementById("screen-aura");
  pauseModal = document.getElementById("pause-modal");
  settingsModal = document.getElementById("settings-modal");
  creditsModal = document.getElementById("credits-modal");
  victoryModal = document.getElementById("victory-modal");
  btnContinue = document.getElementById("btn-continue");
  btnHudMute = document.getElementById("btn-hud-mute");
  hudStageTag = document.getElementById("hud-stage-tag");
  hudObjective = document.getElementById("hud-objective");
  compassTrack = document.getElementById("compass-track");
  reticle = document.getElementById("reticle");
  contextPrompt = document.getElementById("context-prompt");
  promptKey = document.getElementById("prompt-key");
  promptText = document.getElementById("prompt-text");
  toastEl = document.getElementById("toast-msg");
  vesselIcon = document.getElementById("vessel-icon");
  vesselStateTag = document.getElementById("vessel-state-tag");
  vesselName = document.getElementById("vessel-name");
  abilityName = document.getElementById("ability-name");
  abilitySub = document.getElementById("ability-sub");
  abilityCdFill = document.getElementById("ability-cd-fill");
  hintExit = document.getElementById("hint-exit");
  statTime = document.getElementById("stat-time");
  statPossessions = document.getElementById("stat-possessions");
  // Settings inputs
  setMaster = document.getElementById("set-master");
  setMusic = document.getElementById("set-music");
  setSfx = document.getElementById("set-sfx");
  setSens = document.getElementById("set-sens");
  setInvert = document.getElementById("set-invert");
  compassTicks = [];
  compassMarker;
  toastTimer = 0;
  settings;
  settingsReturnToPause = false;
  constructor(settings, handlers) {
    this.settings = { ...settings };
    for (const pt of COMPASS_POINTS) {
      const el = document.createElement("span");
      el.className = pt.cardinal ? "compass-tick cardinal" : "compass-tick";
      el.textContent = pt.label;
      this.compassTrack.appendChild(el);
      this.compassTicks.push({ el, angle: pt.angle });
    }
    this.compassMarker = document.createElement("div");
    this.compassMarker.className = "compass-marker";
    this.compassTrack.appendChild(this.compassMarker);
    if (window.matchMedia && window.matchMedia("(pointer: coarse)").matches) {
      const hint = document.getElementById("menu-controls-hint");
      if (hint) {
        hint.textContent = "Left Pad Move \u2022 Drag to Look \u2022 Touch Buttons to Possess, Exit & Use Abilities";
      }
    }
    document.getElementById("btn-new-game")?.addEventListener("click", () => handlers.onNewGame());
    this.btnContinue.addEventListener("click", () => handlers.onContinue());
    document.getElementById("btn-settings")?.addEventListener("click", () => {
      this.settingsReturnToPause = false;
      this.settingsModal.classList.add("open");
    });
    document.getElementById("btn-credits")?.addEventListener("click", () => {
      this.creditsModal.classList.add("open");
    });
    document.getElementById("btn-credits-close")?.addEventListener("click", () => {
      this.creditsModal.classList.remove("open");
    });
    document.getElementById("btn-resume")?.addEventListener("click", () => handlers.onResume());
    document.getElementById("btn-restart")?.addEventListener("click", () => handlers.onRestart());
    document.getElementById("btn-pause-settings")?.addEventListener("click", () => {
      this.settingsReturnToPause = true;
      this.pauseModal.classList.remove("open");
      this.settingsModal.classList.add("open");
    });
    document.getElementById("btn-main-menu")?.addEventListener("click", () => handlers.onMainMenu());
    document.getElementById("btn-hud-pause")?.addEventListener("click", () => handlers.onPauseClick());
    this.btnHudMute.addEventListener("click", () => handlers.onMuteToggle());
    document.getElementById("btn-play-again")?.addEventListener("click", () => handlers.onRestart());
    document.getElementById("btn-victory-menu")?.addEventListener("click", () => handlers.onMainMenu());
    this.syncSettingsInputs(settings);
    const emitSettings = () => {
      this.settings = {
        ...this.settings,
        masterVolume: parseFloat(this.setMaster.value),
        musicVolume: parseFloat(this.setMusic.value),
        sfxVolume: parseFloat(this.setSfx.value),
        sensitivity: parseFloat(this.setSens.value),
        invertY: this.setInvert.checked
      };
      handlers.onSettingsChange({ ...this.settings });
    };
    this.setMaster.addEventListener("input", emitSettings);
    this.setMusic.addEventListener("input", emitSettings);
    this.setSfx.addEventListener("input", emitSettings);
    this.setSens.addEventListener("input", emitSettings);
    this.setInvert.addEventListener("change", emitSettings);
    document.getElementById("btn-settings-close")?.addEventListener("click", () => {
      this.settingsModal.classList.remove("open");
      if (this.settingsReturnToPause) {
        this.pauseModal.classList.add("open");
      }
    });
  }
  syncSettingsInputs(settings) {
    this.settings = { ...settings };
    this.setMaster.value = String(settings.masterVolume);
    this.setMusic.value = String(settings.musicVolume);
    this.setSfx.value = String(settings.sfxVolume);
    this.setSens.value = String(settings.sensitivity);
    this.setInvert.checked = settings.invertY;
    this.btnHudMute.textContent = settings.muted ? "MUTE" : "SFX";
  }
  setHasSave(hasSave) {
    this.btnContinue.classList.toggle("hidden", !hasSave);
  }
  setScreen(screen) {
    this.mainMenu.classList.toggle("hidden", screen !== "title");
    this.hud.classList.toggle("visible", screen === "playing");
    this.pauseModal.classList.toggle("open", screen === "paused");
    this.victoryModal.classList.toggle("open", screen === "gameover");
    if (screen !== "paused") {
      this.settingsModal.classList.remove("open");
    }
    if (screen !== "title") {
      this.creditsModal.classList.remove("open");
    }
  }
  updateBody(body) {
    const cfg = BODY_CONFIGS[body];
    this.vesselIcon.innerHTML = cfg.iconSvg;
    this.vesselStateTag.textContent = cfg.speciesTag;
    this.vesselName.textContent = cfg.name;
    this.abilityName.textContent = cfg.abilityName;
    this.abilitySub.textContent = cfg.abilityDesc;
    this.hintExit.style.display = body === "echo" ? "none" : "inline";
  }
  updateAura(body, scentActive) {
    this.screenAura.classList.toggle("scent-mode", scentActive);
    this.screenAura.classList.toggle("echo-mode", !scentActive && body === "echo");
  }
  updateStage(stage) {
    const info = STAGE_INFO[stage];
    this.hudStageTag.textContent = info.tag;
    this.hudObjective.textContent = info.text;
  }
  updateAbilityCooldown(readyFraction) {
    this.abilityCdFill.style.width = `${Math.max(0, Math.min(100, readyFraction * 100))}%`;
  }
  setContextPrompt(key, text) {
    if (key && text) {
      this.promptKey.textContent = key;
      this.promptText.textContent = text;
      this.contextPrompt.classList.add("visible");
      this.reticle.classList.add("locked");
    } else {
      this.contextPrompt.classList.remove("visible");
      this.reticle.classList.remove("locked");
    }
  }
  showToast(message, duration = 3) {
    this.toastEl.textContent = message;
    this.toastEl.classList.add("visible");
    this.toastTimer = duration;
  }
  updateToast(dt) {
    if (this.toastTimer > 0) {
      this.toastTimer -= dt;
      if (this.toastTimer <= 0) {
        this.toastEl.classList.remove("visible");
      }
    }
  }
  /**
   * Updates the minimalist top compass bar using camera yaw (0 = North/-Z) and angle to current objective.
   */
  updateCompass(cameraYaw, objectiveWorldAngle) {
    const heading = -cameraYaw;
    const fovSpan = Math.PI * 0.72;
    const wrap = (a) => {
      let r = a;
      while (r > Math.PI) r -= Math.PI * 2;
      while (r < -Math.PI) r += Math.PI * 2;
      return r;
    };
    for (const t of this.compassTicks) {
      const diff = wrap(t.angle - heading);
      if (Math.abs(diff) > fovSpan * 0.55) {
        t.el.style.display = "none";
      } else {
        t.el.style.display = "block";
        const pct = 50 + diff / fovSpan * 100;
        t.el.style.left = `${pct}%`;
      }
    }
    const objDiff = wrap(objectiveWorldAngle - heading);
    const clampedPct = Math.max(6, Math.min(94, 50 + objDiff / fovSpan * 100));
    this.compassMarker.style.left = `${clampedPct}%`;
  }
  showVictory(elapsedSeconds, possessions) {
    const mins = Math.floor(elapsedSeconds / 60);
    const secs = Math.floor(elapsedSeconds % 60);
    this.statTime.textContent = `${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}`;
    this.statPossessions.textContent = String(Math.max(3, possessions));
    this.setScreen("gameover");
  }
};

// src/world.ts
import * as THREE2 from "three";
var ForgottenValleyWorld = class {
  group = new THREE2.Group();
  cameraRayMeshes = [];
  boxColliders = [];
  cylColliders = [];
  // Key interactive world landmarks
  foxTunnelEntrance = new THREE2.Vector3(14, 0, 10);
  foxTunnelExit = new THREE2.Vector3(14, 0, -2);
  runePedestalPos = new THREE2.Vector3(9.2, 0, -14.2);
  sealedGatePos = new THREE2.Vector3(0, 0, -22);
  crackedWallPos = new THREE2.Vector3(-14, 0, -48);
  sanctuaryPos = new THREE2.Vector3(-16, 0, -66);
  // Interactive visual references
  gateMesh;
  gateOpenProgress = 0;
  gateOpen = false;
  gateCollider;
  runeCrystal;
  runeLight;
  crackedWallGroup = new THREE2.Group();
  crackedWallCollider;
  wallShattered = false;
  debrisChunks = [];
  // Optional tactile Stoneback boulder & pressure plate
  boulderMesh;
  boulderPos = new THREE2.Vector3(-6.5, 0, -44);
  pressurePlatePos = new THREE2.Vector3(-10, 0, -44);
  plateActivated = false;
  plateMesh;
  // Scent vision hidden trail (illuminates when Fox activates F)
  scentGroup = new THREE2.Group();
  scentNodes = [];
  scentIntensity = 0;
  // Sanctuary awakening elements
  sanctuaryCrystal = null;
  awakeningBeams = [];
  awakeningLight;
  awakeningProgress = 0;
  // Animated water, waterfall, and floating forest motes
  waterMesh;
  waterfallParticles;
  forestMotes;
  shockwaveRing;
  shockwaveTimer = 0;
  time = 0;
  // Textures
  grassTex;
  stoneTex;
  constructor(scene) {
    const texLoader = new THREE2.TextureLoader();
    this.grassTex = texLoader.load("assets/textures/grass_moss.png");
    this.grassTex.colorSpace = THREE2.SRGBColorSpace;
    this.grassTex.wrapS = THREE2.RepeatWrapping;
    this.grassTex.wrapT = THREE2.RepeatWrapping;
    this.grassTex.repeat.set(24, 24);
    this.stoneTex = texLoader.load("assets/textures/ancient_stone.png");
    this.stoneTex.colorSpace = THREE2.SRGBColorSpace;
    this.stoneTex.wrapS = THREE2.RepeatWrapping;
    this.stoneTex.wrapT = THREE2.RepeatWrapping;
    this.stoneTex.repeat.set(3, 2);
    this.buildTerrain();
    this.buildRiverAndWaterfall();
    this.buildStage1FoxTunnel();
    this.buildStage2RuinGate();
    this.buildStage3CrackedWallAndBoulder();
    this.buildScentTrail();
    this.buildAtmosphericMotes();
    this.buildShockwaveRing();
    scene.add(this.group);
  }
  /**
   * Continuous analytical heightfield for The Forgotten Valley.
   * Flat playable clearings & pathways, gentle rolling hills, carved riverbed, and outer valley rim.
   */
  getTerrainHeight(x, z) {
    let h = Math.sin(x * 0.045) * Math.cos(z * 0.045) * 1.15 + Math.sin(x * 0.11 + z * 0.07) * 0.35;
    const flatten = (cx, cz, r, targetH) => {
      const d = Math.hypot(x - cx, z - cz);
      if (d < r) {
        const t = 1 - d / r;
        const smooth = t * t * (3 - 2 * t);
        h = h * (1 - smooth) + targetH * smooth;
      }
    };
    flatten(0, 42, 13, 0.2);
    flatten(2.5, 25, 11, 0.25);
    flatten(14, 4, 10, 0.25);
    flatten(12, -16, 13, 0.3);
    flatten(0, -22, 9, 0.35);
    flatten(-6, -39, 14, 0.35);
    flatten(-14, -48, 8, 0.4);
    flatten(-16, -66, 14, 1.1);
    const riverZ = -22 + Math.sin(x * 0.08) * 3.5;
    const distRiver = Math.abs(z - riverZ);
    const onBridge = Math.abs(x) < 4.2 && Math.abs(z + 22) < 6.5;
    if (distRiver < 5.5 && !onBridge) {
      const t = 1 - distRiver / 5.5;
      h -= t * t * 1.9;
    }
    const radial = Math.hypot(x * 0.95, (z + 12) * 0.78);
    if (radial > 58) {
      const rim = (radial - 58) / 22;
      h += rim * rim * 11.5;
    }
    return h;
  }
  buildTerrain() {
    const size = 180;
    const segs = 128;
    const geo = new THREE2.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);
    const pos = geo.attributes.position;
    const colors = new Float32Array(pos.count * 3);
    const col = new THREE2.Color();
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const z = pos.getZ(i);
      const y = this.getTerrainHeight(x, z);
      pos.setY(i, y);
      if (y < -0.35) {
        col.setRGB(0.62, 0.72, 0.65);
      } else if (y > 3.5) {
        col.setRGB(0.56, 0.62, 0.54);
      } else {
        const pathDist = Math.min(
          Math.abs(x - 1.5) * (z > 6 && z < 44 ? 1 : 9),
          Math.abs(x - 14) * (z > -18 && z < 16 ? 1 : 9),
          Math.abs(z + 22) * (x > -8 && x < 14 ? 1 : 9)
        );
        if (pathDist < 2.8) {
          col.setRGB(0.95, 0.9, 0.76);
        } else {
          col.setRGB(0.84, 0.96, 0.84);
        }
      }
      colors[i * 3] = col.r;
      colors[i * 3 + 1] = col.g;
      colors[i * 3 + 2] = col.b;
    }
    geo.setAttribute("color", new THREE2.BufferAttribute(colors, 3));
    geo.computeVertexNormals();
    if (typeof geo.computeBoundsTree === "function") {
      geo.computeBoundsTree();
    }
    const mat = new THREE2.MeshStandardMaterial({
      map: this.grassTex,
      vertexColors: true,
      roughness: 0.92,
      metalness: 0
    });
    const terrain = new THREE2.Mesh(geo, mat);
    terrain.receiveShadow = true;
    this.group.add(terrain);
    this.cameraRayMeshes.push(terrain);
  }
  buildRiverAndWaterfall() {
    const waterGeo = new THREE2.PlaneGeometry(140, 26, 32, 8);
    waterGeo.rotateX(-Math.PI / 2);
    const waterMat = new THREE2.MeshStandardMaterial({
      color: 2537648,
      emissive: 671035,
      emissiveIntensity: 0.35,
      roughness: 0.14,
      metalness: 0.35,
      transparent: true,
      opacity: 0.84
    });
    this.waterMesh = new THREE2.Mesh(waterGeo, waterMat);
    this.waterMesh.position.set(0, -0.42, -22);
    this.waterMesh.receiveShadow = true;
    this.group.add(this.waterMesh);
    const bridgeMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 13683640,
      roughness: 0.85
    });
    const bridgeDeck = new THREE2.Mesh(new THREE2.BoxGeometry(6.8, 0.7, 11.5), bridgeMat);
    bridgeDeck.position.set(0, 0.08, -22);
    bridgeDeck.receiveShadow = true;
    bridgeDeck.castShadow = true;
    this.group.add(bridgeDeck);
    this.cameraRayMeshes.push(bridgeDeck);
    for (const sx of [-3.15, 3.15]) {
      const parapet = new THREE2.Mesh(new THREE2.BoxGeometry(0.45, 0.85, 11.5), bridgeMat);
      parapet.position.set(sx, 0.75, -22);
      parapet.castShadow = true;
      parapet.receiveShadow = true;
      this.group.add(parapet);
    }
    const wfCliff = new THREE2.Mesh(
      new THREE2.CylinderGeometry(4.5, 6.2, 14, 9),
      new THREE2.MeshStandardMaterial({ map: this.stoneTex, color: 8094328, roughness: 0.92 })
    );
    wfCliff.position.set(-28, 5.5, -23);
    wfCliff.castShadow = true;
    wfCliff.receiveShadow = true;
    this.group.add(wfCliff);
    const wfSheet = new THREE2.Mesh(
      new THREE2.PlaneGeometry(4.2, 12.5),
      new THREE2.MeshBasicMaterial({
        color: 8254958,
        transparent: true,
        opacity: 0.62,
        side: THREE2.DoubleSide
      })
    );
    wfSheet.position.set(-24.2, 5.2, -22);
    wfSheet.rotation.y = Math.PI * 0.48;
    this.group.add(wfSheet);
    const count = 48;
    const arr = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      arr[i * 3] = -24 + (Math.random() - 0.5) * 4.5;
      arr[i * 3 + 1] = Math.random() * 11;
      arr[i * 3 + 2] = -22 + (Math.random() - 0.5) * 4.5;
    }
    const mistGeo = new THREE2.BufferGeometry();
    mistGeo.setAttribute("position", new THREE2.BufferAttribute(arr, 3));
    const mistMat = new THREE2.PointsMaterial({
      color: 14679801,
      size: 0.85,
      transparent: true,
      opacity: 0.55,
      depthWrite: false
    });
    this.waterfallParticles = new THREE2.Points(mistGeo, mistMat);
    this.group.add(this.waterfallParticles);
  }
  /**
   * Stage 1: Natural Rock Ridge dividing Southern Forest from Sunken Ruin Courtyard,
   * pierced ONLY by a low mossy Fox Burrow Tunnel at x=14, z=4 (height 1.15m).
   */
  buildStage1FoxTunnel() {
    const rockMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 8291703,
      roughness: 0.9
    });
    const vineMat = new THREE2.MeshStandardMaterial({
      color: 2513970,
      roughness: 0.85
    });
    const leftWall = new THREE2.Mesh(new THREE2.BoxGeometry(57, 6.2, 4.6), rockMat);
    leftWall.position.set(-17.3, 3, 4);
    leftWall.castShadow = true;
    leftWall.receiveShadow = true;
    this.group.add(leftWall);
    this.cameraRayMeshes.push(leftWall);
    this.boxColliders.push({
      id: "ridge_left",
      minX: -46,
      maxX: 11.4,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      blocksEcho: true
    });
    const rightWall = new THREE2.Mesh(new THREE2.BoxGeometry(31.4, 6.2, 4.6), rockMat);
    rightWall.position.set(32.3, 3, 4);
    rightWall.castShadow = true;
    rightWall.receiveShadow = true;
    this.group.add(rightWall);
    this.cameraRayMeshes.push(rightWall);
    this.boxColliders.push({
      id: "ridge_right",
      minX: 16.6,
      maxX: 48,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      blocksEcho: true
    });
    const tunnelRoof = new THREE2.Mesh(new THREE2.BoxGeometry(6, 4.5, 5.2), rockMat);
    tunnelRoof.position.set(14, 3.65, 4);
    tunnelRoof.castShadow = true;
    tunnelRoof.receiveShadow = true;
    this.group.add(tunnelRoof);
    this.cameraRayMeshes.push(tunnelRoof);
    const vineTrim = new THREE2.Mesh(new THREE2.BoxGeometry(5.6, 0.45, 5.4), vineMat);
    vineTrim.position.set(14, 1.45, 4);
    this.group.add(vineTrim);
    this.boxColliders.push({
      id: "fox_tunnel_low_ceiling",
      minX: 11.4,
      maxX: 16.6,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      ceilingHeight: 1.15,
      blocksEcho: true
    });
    const boulderCoords = [
      [-8, 4.5, 3.2],
      [2, 3.8, 3.6],
      [8.8, 4.2, 2.8],
      [19.2, 4.2, 2.9],
      [25, 4.8, 3.4]
    ];
    for (const [bx, bz, br] of boulderCoords) {
      const b = new THREE2.Mesh(new THREE2.DodecahedronGeometry(br, 1), rockMat);
      b.position.set(bx, this.getTerrainHeight(bx, bz) + br * 0.45, bz);
      b.scale.set(1.2, 0.9, 1);
      b.castShadow = true;
      b.receiveShadow = true;
      this.group.add(b);
    }
  }
  /**
   * Stage 2: Ancient Sealed Stone Gate blocking the river bridge at (0, y, -22)
   * and Ancient Rune Pedestal at (9.2, y, -18.5) that only Human Scout can activate.
   */
  buildStage2RuinGate() {
    const stoneMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 12762798,
      roughness: 0.86
    });
    const wallLeft = new THREE2.Mesh(new THREE2.BoxGeometry(36, 5.5, 2.4), stoneMat);
    wallLeft.position.set(-21.5, 2.6, -22);
    wallLeft.castShadow = true;
    wallLeft.receiveShadow = true;
    this.group.add(wallLeft);
    this.cameraRayMeshes.push(wallLeft);
    this.boxColliders.push({
      id: "river_wall_left",
      minX: -40,
      maxX: -3.5,
      minY: -2,
      maxY: 8,
      minZ: -23.5,
      maxZ: -20.5,
      active: true,
      blocksEcho: true
    });
    const wallRight = new THREE2.Mesh(new THREE2.BoxGeometry(36, 5.5, 2.4), stoneMat);
    wallRight.position.set(21.5, 2.6, -22);
    wallRight.castShadow = true;
    wallRight.receiveShadow = true;
    this.group.add(wallRight);
    this.cameraRayMeshes.push(wallRight);
    this.boxColliders.push({
      id: "river_wall_right",
      minX: 3.5,
      maxX: 40,
      minY: -2,
      maxY: 8,
      minZ: -23.5,
      maxZ: -20.5,
      active: true,
      blocksEcho: true
    });
    const gateMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 10134427,
      emissive: 1460806,
      emissiveIntensity: 0.35,
      roughness: 0.82
    });
    this.gateMesh = new THREE2.Mesh(new THREE2.BoxGeometry(7.2, 4.8, 1.2), gateMat);
    this.gateMesh.position.set(0, 2.5, -22);
    this.gateMesh.castShadow = true;
    this.gateMesh.receiveShadow = true;
    this.group.add(this.gateMesh);
    this.cameraRayMeshes.push(this.gateMesh);
    this.gateCollider = {
      id: "sealed_stone_gate",
      minX: -3.6,
      maxX: 3.6,
      minY: -2,
      maxY: 8,
      minZ: -23.1,
      maxZ: -20.9,
      active: true,
      blocksEcho: true
    };
    this.boxColliders.push(this.gateCollider);
    const py = this.getTerrainHeight(this.runePedestalPos.x, this.runePedestalPos.z);
    this.runePedestalPos.y = py;
    const pedBase = new THREE2.Mesh(new THREE2.CylinderGeometry(0.65, 0.88, 1.35, 8), stoneMat);
    pedBase.position.set(this.runePedestalPos.x, py + 0.67, this.runePedestalPos.z);
    pedBase.castShadow = true;
    pedBase.receiveShadow = true;
    this.group.add(pedBase);
    const crystalMat = new THREE2.MeshStandardMaterial({
      color: 6485988,
      emissive: 3530956,
      emissiveIntensity: 1.4,
      roughness: 0.2
    });
    this.runeCrystal = new THREE2.Mesh(new THREE2.OctahedronGeometry(0.36, 0), crystalMat);
    this.runeCrystal.position.set(this.runePedestalPos.x, py + 1.85, this.runePedestalPos.z);
    this.group.add(this.runeCrystal);
    this.runeLight = new THREE2.PointLight(6222559, 2.8, 9, 1.6);
    this.runeLight.position.copy(this.runeCrystal.position);
    this.group.add(this.runeLight);
    this.cylColliders.push({ x: this.runePedestalPos.x, z: this.runePedestalPos.z, radius: 0.85 });
  }
  /**
   * Stage 3: Basalt Gorge wall with a massive Cracked Stone Obstruction at (-14, y, -48)
   * that ONLY the Stoneback's Heavy Smash can shatter, plus a pushable boulder & pressure plate.
   */
  buildStage3CrackedWallAndBoulder() {
    const cliffMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 7304046,
      roughness: 0.92
    });
    const leftCliff = new THREE2.Mesh(new THREE2.BoxGeometry(34, 7.2, 4.2), cliffMat);
    leftCliff.position.set(-34.8, 3.5, -48);
    leftCliff.castShadow = true;
    leftCliff.receiveShadow = true;
    this.group.add(leftCliff);
    this.cameraRayMeshes.push(leftCliff);
    this.boxColliders.push({
      id: "gorge_left",
      minX: -52,
      maxX: -17.8,
      minY: -2,
      maxY: 9,
      minZ: -50.2,
      maxZ: -45.8,
      active: true,
      blocksEcho: true
    });
    const rightCliff = new THREE2.Mesh(new THREE2.BoxGeometry(56, 7.2, 4.2), cliffMat);
    rightCliff.position.set(17.8, 3.5, -48);
    rightCliff.castShadow = true;
    rightCliff.receiveShadow = true;
    this.group.add(rightCliff);
    this.cameraRayMeshes.push(rightCliff);
    this.boxColliders.push({
      id: "gorge_right",
      minX: -10.2,
      maxX: 46,
      minY: -2,
      maxY: 9,
      minZ: -50.2,
      maxZ: -45.8,
      active: true,
      blocksEcho: true
    });
    const wallY = this.getTerrainHeight(-14, -48);
    this.crackedWallPos.y = wallY;
    const crackedMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 10195586,
      emissive: 14255922,
      emissiveIntensity: 0.25,
      roughness: 0.88
    });
    const fissureMat = new THREE2.MeshBasicMaterial({ color: 16758861 });
    const mainSlab = new THREE2.Mesh(new THREE2.BoxGeometry(7.6, 5.2, 2.2), crackedMat);
    mainSlab.position.set(-14, wallY + 2.6, -48);
    mainSlab.castShadow = true;
    mainSlab.receiveShadow = true;
    this.crackedWallGroup.add(mainSlab);
    for (let i = 0; i < 5; i++) {
      const crack = new THREE2.Mesh(new THREE2.BoxGeometry(0.16, 2.4 + i % 2 * 0.9, 2.32), fissureMat);
      crack.position.set(-16.2 + i * 1.1, wallY + 2.3 + i % 2 * 0.4, -48);
      crack.rotation.z = (i % 2 === 0 ? 1 : -1) * 0.28;
      this.crackedWallGroup.add(crack);
    }
    this.group.add(this.crackedWallGroup);
    this.cameraRayMeshes.push(mainSlab);
    this.crackedWallCollider = {
      id: "cracked_stone_wall",
      minX: -17.9,
      maxX: -10.1,
      minY: -2,
      maxY: 9,
      minZ: -49.5,
      maxZ: -46.5,
      active: true,
      blocksEcho: true
    };
    this.boxColliders.push(this.crackedWallCollider);
    const by = this.getTerrainHeight(this.boulderPos.x, this.boulderPos.z);
    this.boulderPos.y = by + 1.05;
    this.boulderMesh = new THREE2.Mesh(
      new THREE2.DodecahedronGeometry(1.1, 1),
      new THREE2.MeshStandardMaterial({ map: this.stoneTex, color: 8819840, roughness: 0.9 })
    );
    this.boulderMesh.position.copy(this.boulderPos);
    this.boulderMesh.castShadow = true;
    this.boulderMesh.receiveShadow = true;
    this.group.add(this.boulderMesh);
    const py = this.getTerrainHeight(this.pressurePlatePos.x, this.pressurePlatePos.z);
    this.pressurePlatePos.y = py;
    this.plateMesh = new THREE2.Mesh(
      new THREE2.CylinderGeometry(1.5, 1.65, 0.24, 16),
      new THREE2.MeshStandardMaterial({
        color: 6056034,
        emissive: 1854022,
        emissiveIntensity: 0.4,
        roughness: 0.75
      })
    );
    this.plateMesh.position.set(this.pressurePlatePos.x, py + 0.12, this.pressurePlatePos.z);
    this.plateMesh.receiveShadow = true;
    this.group.add(this.plateMesh);
  }
  /**
   * Hidden Scent Trail from the Fox's clearing through the Low Fox Tunnel into the Sunken Ruin Courtyard.
   */
  buildScentTrail() {
    const waypoints = [
      [3, 24],
      [5.5, 20.5],
      [8.5, 17],
      [11.5, 13.5],
      [13.8, 10.2],
      [14, 7],
      [14, 4],
      [14, 1],
      [14, -2.5],
      [14, -7],
      [14, -12]
    ];
    const geo = new THREE2.SphereGeometry(0.28, 10, 8);
    for (let i = 0; i < waypoints.length; i++) {
      const [wx, wz] = waypoints[i];
      const wy = this.getTerrainHeight(wx, wz) + 0.45;
      const mat = new THREE2.MeshBasicMaterial({
        color: i % 2 === 0 ? 16110702 : 6222559,
        transparent: true,
        opacity: 0,
        blending: THREE2.AdditiveBlending,
        depthWrite: false
      });
      const orb = new THREE2.Mesh(geo, mat);
      orb.position.set(wx, wy, wz);
      this.scentGroup.add(orb);
      this.scentNodes.push(orb);
    }
    this.group.add(this.scentGroup);
  }
  buildAtmosphericMotes() {
    const count = 160;
    const arr = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      arr[i * 3] = (Math.random() - 0.5) * 110;
      arr[i * 3 + 1] = 0.8 + Math.random() * 9;
      arr[i * 3 + 2] = -70 + Math.random() * 120;
    }
    const geo = new THREE2.BufferGeometry();
    geo.setAttribute("position", new THREE2.BufferAttribute(arr, 3));
    const mat = new THREE2.PointsMaterial({
      color: 16247726,
      size: 0.24,
      transparent: true,
      opacity: 0.55,
      blending: THREE2.AdditiveBlending,
      depthWrite: false
    });
    this.forestMotes = new THREE2.Points(geo, mat);
    this.group.add(this.forestMotes);
  }
  buildShockwaveRing() {
    const geo = new THREE2.RingGeometry(0.5, 1.25, 32);
    geo.rotateX(-Math.PI / 2);
    const mat = new THREE2.MeshBasicMaterial({
      color: 16765306,
      transparent: true,
      opacity: 0,
      side: THREE2.DoubleSide,
      blending: THREE2.AdditiveBlending,
      depthWrite: false
    });
    this.shockwaveRing = new THREE2.Mesh(geo, mat);
    this.shockwaveRing.visible = false;
    this.group.add(this.shockwaveRing);
  }
  /**
   * Loads Blender .glb environment models (instanced forest trees, ancient arches, awakening sanctuary).
   */
  async loadEnvironmentModels(loader) {
    const [treeGltf, archGltf, sanctuaryGltf] = await Promise.all([
      loader.loadAsync("assets/models/ancient_tree.glb"),
      loader.loadAsync("assets/models/ruin_arch.glb"),
      loader.loadAsync("assets/models/sanctuary.glb")
    ]);
    const treeTemplate = treeGltf.scene;
    const treePositions = [
      // Spawn clearing border (unobstructed North view!)
      [-9, 44, 1.1],
      [10, 43, 1.2],
      [-13, 36, 1.05],
      [13, 35, 1.15],
      [-8, 28, 1.25],
      [11, 26, 0.95],
      [-15, 22, 1.3],
      [18, 21, 1.1],
      [-10, 14, 1.15],
      [3, 13, 0.95],
      [22, 14, 1.2],
      [-18, 12, 1.3],
      // Sunken Ruin Courtyard border
      [24, -4, 1.15],
      [25, -14, 1.25],
      [20, -20, 1],
      [5, -6, 0.9],
      [-9, -8, 1.2],
      [-17, -12, 1.3],
      // Basalt Gorge & Riverbank
      [14, -30, 1.2],
      [9, -37, 1.1],
      [4, -44, 1.25],
      [-18, -32, 1.15],
      [-23, -41, 1.3],
      [-28, -33, 1.1],
      // Sanctuary grove
      [-28, -62, 1.2],
      [-27, -73, 1.3],
      [-4, -61, 1.15],
      [-5, -72, 1.2],
      [-16, -79, 1.35],
      // Outer lush forest canopy ring
      [-26, 34, 1.4],
      [26, 32, 1.35],
      [-28, 16, 1.4],
      [29, 8, 1.3],
      [30, -28, 1.4],
      [-32, -52, 1.35],
      [12, -56, 1.3],
      [0, -76, 1.35]
    ];
    for (let i = 0; i < treePositions.length; i++) {
      const [tx, tz, scale] = treePositions[i];
      const clone = treeTemplate.clone(true);
      const ty = this.getTerrainHeight(tx, tz);
      clone.position.set(tx, ty - 0.15, tz);
      clone.scale.setScalar(scale);
      clone.rotation.y = i * 2.39996 % (Math.PI * 2);
      clone.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
        }
      });
      this.group.add(clone);
      this.cylColliders.push({ x: tx, z: tz, radius: 0.65 * scale });
    }
    const archSpots = [
      [1.2, 31, 0.08],
      // Framing the opening sightline toward the Fox!
      [14, -10.5, 0],
      // Framing the Sunken Ruin Courtyard
      [0, -22, 0]
      // Framing the Sealed Bridge Gate
    ];
    for (const [ax, az, rot] of archSpots) {
      const arch = archGltf.scene.clone(true);
      arch.position.set(ax, this.getTerrainHeight(ax, az) - 0.1, az);
      arch.rotation.y = rot;
      arch.traverse((c) => {
        if (c.isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
        }
      });
      this.group.add(arch);
    }
    const sy = this.getTerrainHeight(this.sanctuaryPos.x, this.sanctuaryPos.z);
    this.sanctuaryPos.y = sy;
    const sanc = sanctuaryGltf.scene;
    sanc.position.set(this.sanctuaryPos.x, sy - 0.05, this.sanctuaryPos.z);
    sanc.traverse((c) => {
      if (c.isMesh) {
        c.castShadow = true;
        c.receiveShadow = true;
      }
      if (c.name === "sanctuary_crystal") {
        this.sanctuaryCrystal = c;
      }
    });
    this.group.add(sanc);
    this.awakeningLight = new THREE2.PointLight(6222559, 4, 20, 1.5);
    this.awakeningLight.position.set(this.sanctuaryPos.x, sy + 3.5, this.sanctuaryPos.z);
    this.group.add(this.awakeningLight);
    const beamGeo = new THREE2.CylinderGeometry(0.28, 0.55, 28, 12, 1, true);
    const beamMat = new THREE2.MeshBasicMaterial({
      color: 8322288,
      transparent: true,
      opacity: 0,
      blending: THREE2.AdditiveBlending,
      side: THREE2.DoubleSide,
      depthWrite: false
    });
    const centralBeam = new THREE2.Mesh(beamGeo, beamMat);
    centralBeam.position.set(this.sanctuaryPos.x, sy + 14, this.sanctuaryPos.z);
    this.group.add(centralBeam);
    this.awakeningBeams.push(centralBeam);
  }
  openGate() {
    if (this.gateOpen) return;
    this.gateOpen = true;
    this.gateCollider.active = false;
    this.runeCrystal.material.emissive.setHex(16765545);
    this.runeLight.color.setHex(16765545);
    this.runeLight.intensity = 5.5;
  }
  shatterCrackedWall() {
    if (this.wallShattered) return;
    this.wallShattered = true;
    this.crackedWallCollider.active = false;
    this.crackedWallGroup.visible = false;
    const chunkMat = new THREE2.MeshStandardMaterial({
      map: this.stoneTex,
      color: 10195586,
      roughness: 0.9
    });
    const baseY = this.crackedWallPos.y;
    for (let i = 0; i < 20; i++) {
      const size = 0.45 + Math.random() * 0.65;
      const mesh = new THREE2.Mesh(new THREE2.DodecahedronGeometry(size, 0), chunkMat);
      mesh.position.set(
        this.crackedWallPos.x + (Math.random() - 0.5) * 6.5,
        baseY + 0.6 + Math.random() * 3.8,
        this.crackedWallPos.z + (Math.random() - 0.5) * 1.4
      );
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
      this.debrisChunks.push({
        mesh,
        vel: new THREE2.Vector3(
          (Math.random() - 0.5) * 9.5,
          3.5 + Math.random() * 6.5,
          -4.5 - Math.random() * 8
        ),
        rotVel: new THREE2.Vector3(
          (Math.random() - 0.5) * 7,
          (Math.random() - 0.5) * 7,
          (Math.random() - 0.5) * 7
        ),
        settled: false
      });
    }
  }
  triggerShockwave(pos) {
    this.shockwaveRing.position.set(pos.x, this.getTerrainHeight(pos.x, pos.z) + 0.18, pos.z);
    this.shockwaveRing.scale.setScalar(0.5);
    this.shockwaveRing.visible = true;
    this.shockwaveTimer = 0.75;
  }
  resetWorldState(gateOpen, wallShattered) {
    this.gateOpen = gateOpen;
    this.gateOpenProgress = gateOpen ? 1 : 0;
    this.gateCollider.active = !gateOpen;
    this.gateMesh.position.y = gateOpen ? 7.3 : 2.5;
    this.runeCrystal.material.emissive.setHex(gateOpen ? 16765545 : 3530956);
    this.runeLight.color.setHex(gateOpen ? 16765545 : 6222559);
    for (const d of this.debrisChunks) {
      this.group.remove(d.mesh);
      d.mesh.geometry.dispose();
    }
    this.debrisChunks = [];
    this.wallShattered = wallShattered;
    this.crackedWallCollider.active = !wallShattered;
    this.crackedWallGroup.visible = !wallShattered;
    this.boulderPos.set(-6.5, this.getTerrainHeight(-6.5, -44) + 1.05, -44);
    this.boulderMesh.position.copy(this.boulderPos);
    this.plateActivated = false;
    this.awakeningProgress = 0;
    for (const b of this.awakeningBeams) {
      b.material.opacity = 0;
    }
  }
  /**
   * Resolves horizontal collisions against active box colliders, trees, valley bounds, and pushable boulder.
   */
  resolveCollision(pos, radius, height, _canFloat, isEcho, isStoneback = false) {
    const cx = pos.x;
    const cz = pos.z + 12;
    const maxR = 64;
    const d = Math.hypot(cx, cz * 0.82);
    if (d > maxR) {
      const s = maxR / d;
      pos.x = cx * s;
      pos.z = cz * s - 12;
    }
    for (const box of this.boxColliders) {
      if (!box.active) continue;
      if (box.ceilingHeight !== void 0) {
        if (!isEcho && height <= box.ceilingHeight) {
          continue;
        }
      }
      const closestX = Math.max(box.minX, Math.min(pos.x, box.maxX));
      const closestZ = Math.max(box.minZ, Math.min(pos.z, box.maxZ));
      const dx = pos.x - closestX;
      const dz = pos.z - closestZ;
      const distSq = dx * dx + dz * dz;
      if (distSq < radius * radius) {
        if (distSq > 1e-6) {
          const dist = Math.sqrt(distSq);
          const push = radius - dist;
          pos.x += dx / dist * push;
          pos.z += dz / dist * push;
        } else {
          const dl = Math.abs(pos.x - box.minX);
          const dr = Math.abs(box.maxX - pos.x);
          const db = Math.abs(pos.z - box.minZ);
          const df = Math.abs(box.maxZ - pos.z);
          const m = Math.min(dl, dr, db, df);
          if (m === dl) pos.x = box.minX - radius;
          else if (m === dr) pos.x = box.maxX + radius;
          else if (m === db) pos.z = box.minZ - radius;
          else pos.z = box.maxZ + radius;
        }
      }
    }
    for (const cyl of this.cylColliders) {
      const dx = pos.x - cyl.x;
      const dz = pos.z - cyl.z;
      const minD = radius + cyl.radius;
      const distSq = dx * dx + dz * dz;
      if (distSq < minD * minD && distSq > 1e-6) {
        const dist = Math.sqrt(distSq);
        const push = minD - dist;
        pos.x += dx / dist * push;
        pos.z += dz / dist * push;
      }
    }
    const bdx = pos.x - this.boulderPos.x;
    const bdz = pos.z - this.boulderPos.z;
    const bMin = radius + 1.1;
    const bDistSq = bdx * bdx + bdz * bdz;
    if (bDistSq < bMin * bMin && bDistSq > 1e-6) {
      const dist = Math.sqrt(bDistSq);
      const overlap = bMin - dist;
      const nx = bdx / dist;
      const nz = bdz / dist;
      if (isStoneback) {
        this.boulderPos.x -= nx * overlap * 0.65;
        this.boulderPos.z -= nz * overlap * 0.65;
        this.boulderPos.y = this.getTerrainHeight(this.boulderPos.x, this.boulderPos.z) + 1.05;
        this.boulderMesh.position.copy(this.boulderPos);
        this.boulderMesh.rotation.z += nx * overlap * 0.5;
        this.boulderMesh.rotation.x -= nz * overlap * 0.5;
        pos.x += nx * overlap * 0.35;
        pos.z += nz * overlap * 0.35;
      } else {
        pos.x += nx * overlap;
        pos.z += nz * overlap;
      }
    }
  }
  update(dt, scentActive) {
    this.time += dt;
    if (this.gateOpen && this.gateOpenProgress < 1) {
      this.gateOpenProgress = Math.min(1, this.gateOpenProgress + dt * 0.55);
      const ease = 1 - Math.pow(1 - this.gateOpenProgress, 3);
      this.gateMesh.position.y = 2.5 + ease * 4.8;
    }
    if (this.runeCrystal) {
      this.runeCrystal.rotation.y += dt * 1.6;
      this.runeCrystal.position.y = this.runePedestalPos.y + 1.85 + Math.sin(this.time * 2.8) * 0.12;
    }
    if (this.sanctuaryCrystal) {
      this.sanctuaryCrystal.rotation.y += dt * (1.2 + this.awakeningProgress * 4);
      this.sanctuaryCrystal.position.y = 3.2 + Math.sin(this.time * 2.2) * 0.18 + this.awakeningProgress * 1.4;
    }
    if (this.awakeningProgress > 0) {
      for (const b of this.awakeningBeams) {
        b.material.opacity = Math.min(0.62, this.awakeningProgress * 0.75);
        b.scale.set(1 + this.awakeningProgress * 1.8, 1, 1 + this.awakeningProgress * 1.8);
      }
      this.awakeningLight.intensity = 4 + this.awakeningProgress * 14;
    }
    const boulderOnPlate = Math.hypot(
      this.boulderPos.x - this.pressurePlatePos.x,
      this.boulderPos.z - this.pressurePlatePos.z
    ) < 1.8;
    if (boulderOnPlate && !this.plateActivated) {
      this.plateActivated = true;
      this.plateMesh.material.emissive.setHex(6222559);
      this.plateMesh.material.emissiveIntensity = 1.6;
    }
    for (const d of this.debrisChunks) {
      if (d.settled) continue;
      d.vel.y -= 20 * dt;
      d.mesh.position.addScaledVector(d.vel, dt);
      d.mesh.rotation.x += d.rotVel.x * dt;
      d.mesh.rotation.y += d.rotVel.y * dt;
      d.mesh.rotation.z += d.rotVel.z * dt;
      const ground = this.getTerrainHeight(d.mesh.position.x, d.mesh.position.z) + 0.35;
      if (d.mesh.position.y <= ground) {
        d.mesh.position.y = ground;
        d.vel.y *= -0.32;
        d.vel.x *= 0.65;
        d.vel.z *= 0.65;
        d.rotVel.multiplyScalar(0.6);
        if (Math.abs(d.vel.y) < 0.5 && d.vel.lengthSq() < 0.35) {
          d.settled = true;
        }
      }
    }
    const targetScent = scentActive ? 1 : 0;
    this.scentIntensity += (targetScent - this.scentIntensity) * Math.min(1, dt * 6);
    for (let i = 0; i < this.scentNodes.length; i++) {
      const node = this.scentNodes[i];
      const mat = node.material;
      if (this.scentIntensity > 0.02) {
        node.visible = true;
        const wave = 0.65 + 0.35 * Math.sin(this.time * 5 - i * 0.6);
        mat.opacity = this.scentIntensity * 0.85 * wave;
        node.scale.setScalar(0.85 + 0.35 * wave);
      } else {
        node.visible = false;
      }
    }
    if (this.shockwaveTimer > 0) {
      this.shockwaveTimer = Math.max(0, this.shockwaveTimer - dt);
      const p = 1 - this.shockwaveTimer / 0.75;
      this.shockwaveRing.scale.setScalar(0.8 + p * 8.5);
      this.shockwaveRing.material.opacity = (1 - p) * 0.85;
      if (this.shockwaveTimer <= 0) this.shockwaveRing.visible = false;
    }
    const wPos = this.waterfallParticles.geometry.attributes.position;
    for (let i = 0; i < wPos.count; i++) {
      let y = wPos.getY(i) - dt * 6.5;
      if (y < -0.2) y = 10.8;
      wPos.setY(i, y);
    }
    wPos.needsUpdate = true;
    this.forestMotes.position.y = Math.sin(this.time * 0.6) * 0.45;
    this.waterMesh.position.y = -0.42 + Math.sin(this.time * 1.4) * 0.04;
  }
};

// src/game.ts
THREE3.BufferGeometry.prototype.computeBoundsTree = computeBoundsTree;
THREE3.BufferGeometry.prototype.disposeBoundsTree = disposeBoundsTree;
THREE3.Mesh.prototype.raycast = acceleratedRaycast;
var VesselGame = class {
  canvas;
  renderer;
  scene;
  camera;
  sunLight;
  timer = new THREE3.Timer();
  world;
  echoVisual;
  hosts;
  hostList;
  audio;
  ui;
  settings = { ...DEFAULT_SETTINGS };
  cachedSave = null;
  unsubscribeAutoSave = () => {
  };
  // Core game state
  screen = "title";
  stage = 1;
  activeBody = "echo";
  foxPassedTunnel = false;
  elapsedTime = 0;
  possessionsCount = 0;
  // Active Echo physical position & velocity (when in spiritual form)
  echoPos = new THREE3.Vector3(
    DEFAULT_POSITIONS.echo.x,
    DEFAULT_POSITIONS.echo.y,
    DEFAULT_POSITIONS.echo.z
  );
  echoVel = new THREE3.Vector3();
  echoYaw = 0;
  // Ability & FX state
  abilityCooldowns = {
    echo: 0,
    fox: 0,
    human: 0,
    stoneback: 0
  };
  scentTimer = 0;
  foxDashTimer = 0;
  foxDashDir = new THREE3.Vector3();
  stepTimer = 0;
  // Possession targeting & transition
  targetedHost = null;
  transition = {
    active: false,
    fromPos: new THREE3.Vector3(),
    toHost: null,
    targetPos: new THREE3.Vector3(),
    progress: 0,
    duration: 0.62
  };
  // Camera state
  camYaw = 0;
  camPitch = 0.24;
  camZoomFactor = 1;
  curCamDist = 4.8;
  curCamHeight = 1.5;
  curCamFov = 60;
  camFocusPos = new THREE3.Vector3(0, 2, 42);
  camShake = 0;
  cameraRaycaster = new THREE3.Raycaster();
  menuOrbitAngle = 0;
  cinematicTimer = 0;
  // Input state
  keys = /* @__PURE__ */ new Set();
  pointerLocked = false;
  mouseDragging = false;
  lastMouseX = 0;
  lastMouseY = 0;
  prevGamepadButtons = [];
  // Reusable math vectors
  tmpForward = new THREE3.Vector3();
  tmpRight = new THREE3.Vector3();
  tmpMove = new THREE3.Vector3();
  tmpCamTarget = new THREE3.Vector3();
  tmpCamDesired = new THREE3.Vector3();
  tmpRayDir = new THREE3.Vector3();
  assetsReady = false;
  rafId = 0;
  constructor(canvas2) {
    this.canvas = canvas2;
    this.renderer = new THREE3.WebGLRenderer({ canvas: canvas2, antialias: true, powerPreference: "high-performance" });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.outputColorSpace = THREE3.SRGBColorSpace;
    this.renderer.toneMapping = THREE3.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE3.PCFShadowMap;
    this.scene = new THREE3.Scene();
    this.scene.background = new THREE3.Color(9490388);
    this.scene.fog = new THREE3.FogExp2(10079417, 78e-4);
    this.camera = new THREE3.PerspectiveCamera(60, 16 / 9, 0.15, 220);
    const hemi = new THREE3.HemisphereLight(11726079, 3036212, 1.45);
    this.scene.add(hemi);
    this.sunLight = new THREE3.DirectionalLight(16773586, 2.85);
    this.sunLight.position.set(28, 46, 26);
    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(2048, 2048);
    this.sunLight.shadow.camera.near = 4;
    this.sunLight.shadow.camera.far = 120;
    const d = 28;
    this.sunLight.shadow.camera.left = -d;
    this.sunLight.shadow.camera.right = d;
    this.sunLight.shadow.camera.top = d;
    this.sunLight.shadow.camera.bottom = -d;
    this.sunLight.shadow.bias = -5e-4;
    this.scene.add(this.sunLight);
    this.scene.add(this.sunLight.target);
    this.world = new ForgottenValleyWorld(this.scene);
    this.echoVisual = new EchoVisual(this.scene);
    const foxSpawn = new THREE3.Vector3(
      DEFAULT_POSITIONS.fox.x,
      this.world.getTerrainHeight(DEFAULT_POSITIONS.fox.x, DEFAULT_POSITIONS.fox.z),
      DEFAULT_POSITIONS.fox.z
    );
    const humanSpawn = new THREE3.Vector3(
      DEFAULT_POSITIONS.human.x,
      this.world.getTerrainHeight(DEFAULT_POSITIONS.human.x, DEFAULT_POSITIONS.human.z),
      DEFAULT_POSITIONS.human.z
    );
    const stoneSpawn = new THREE3.Vector3(
      DEFAULT_POSITIONS.stoneback.x,
      this.world.getTerrainHeight(DEFAULT_POSITIONS.stoneback.x, DEFAULT_POSITIONS.stoneback.z),
      DEFAULT_POSITIONS.stoneback.z
    );
    this.hosts = {
      fox: new HostEntity("fox", foxSpawn),
      human: new HostEntity("human", humanSpawn),
      stoneback: new HostEntity("stoneback", stoneSpawn)
    };
    this.hostList = [this.hosts.fox, this.hosts.human, this.hosts.stoneback];
    for (const h of this.hostList) {
      this.scene.add(h.root);
    }
    this.echoPos.y = this.world.getTerrainHeight(this.echoPos.x, this.echoPos.z) + 1.45;
    this.echoVisual.snapTrail(this.echoPos);
    this.audio = new AudioSystem(this.settings);
    this.ui = new GameUI(this.settings, {
      onNewGame: () => {
        this.audio.unlock();
        this.audio.play("ui_click", 0.7);
        this.startNewGame();
      },
      onContinue: () => {
        this.audio.unlock();
        this.audio.play("ui_click", 0.7);
        this.continueGame();
      },
      onResume: () => {
        this.audio.play("ui_click", 0.7);
        this.resumeGame();
      },
      onRestart: () => {
        this.audio.unlock();
        this.audio.play("ui_click", 0.7);
        this.startNewGame();
      },
      onMainMenu: () => {
        this.audio.play("ui_click", 0.7);
        this.returnToTitle();
      },
      onPauseClick: () => {
        if (this.screen === "playing") this.pauseGame();
        else if (this.screen === "paused") this.resumeGame();
      },
      onMuteToggle: () => {
        this.audio.unlock();
        this.settings.muted = !this.settings.muted;
        this.audio.applySettings(this.settings);
        this.ui.syncSettingsInputs(this.settings);
        void saveSettings(this.settings);
      },
      onSettingsChange: (s) => {
        this.settings = s;
        this.audio.applySettings(s);
        this.ui.syncSettingsInputs(s);
        void saveSettings(s);
      }
    });
    this.bindInputEvents();
    this.handleResize();
    this.registerWindowHandle();
    void this.initAsync();
  }
  async initAsync() {
    const [loadedSettings, loadedSave] = await Promise.all([loadSettings(), loadSave()]);
    this.settings = loadedSettings;
    this.audio.applySettings(this.settings);
    this.ui.syncSettingsInputs(this.settings);
    if (loadedSave && loadedSave.stage >= 1 && loadedSave.stage <= 4) {
      this.cachedSave = loadedSave;
      this.ui.setHasSave(true);
    }
    const loader = new GLTFLoader();
    await Promise.all([
      this.world.loadEnvironmentModels(loader),
      this.hosts.fox.loadModel(loader),
      this.hosts.human.loadModel(loader),
      this.hosts.stoneback.loadModel(loader)
    ]);
    this.assetsReady = true;
    this.unsubscribeAutoSave = registerAutoSave(
      () => this.screen === "playing" ? this.buildSaveData() : null
    );
  }
  startLoop() {
    const tick = (now) => {
      this.rafId = requestAnimationFrame(tick);
      this.timer.update(now);
      const dt = Math.min(0.05, Math.max(1e-3, this.timer.getDelta()));
      this.step(dt);
      this.renderer.render(this.scene, this.camera);
    };
    this.rafId = requestAnimationFrame(tick);
  }
  handleResize() {
    const w = Math.max(1, window.innerWidth);
    const h = Math.max(1, window.innerHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h, false);
  }
  bindInputEvents() {
    window.addEventListener("keydown", (e) => {
      const code = e.code;
      if (code === "Escape") {
        if (this.screen === "playing") {
          this.pauseGame();
        } else if (this.screen === "paused") {
          this.resumeGame();
        }
        return;
      }
      if (this.screen !== "playing") return;
      this.audio.unlock();
      if (!this.keys.has(code)) {
        if (code === "KeyE") this.triggerPossess();
        else if (code === "KeyQ") this.triggerExit();
        else if (code === "KeyF") this.triggerAbility();
        else if (code === "Space") this.triggerJump();
      }
      this.keys.add(code);
    });
    window.addEventListener("keyup", (e) => {
      this.keys.delete(e.code);
    });
    this.canvas.addEventListener("mousedown", (e) => {
      if (this.screen !== "playing") return;
      this.audio.unlock();
      if (e.button === 0 && !this.pointerLocked) {
        this.mouseDragging = true;
        this.lastMouseX = e.clientX;
        this.lastMouseY = e.clientY;
        if (typeof this.canvas.requestPointerLock === "function") {
          try {
            const p = this.canvas.requestPointerLock();
            if (p && typeof p.catch === "function") p.catch(() => {
            });
          } catch {
          }
        }
      }
    });
    window.addEventListener("mouseup", () => {
      this.mouseDragging = false;
    });
    window.addEventListener("mousemove", (e) => {
      if (this.screen !== "playing") return;
      if (this.pointerLocked) {
        this.applyLookDelta(e.movementX, e.movementY);
      } else if (this.mouseDragging) {
        const dx = e.clientX - this.lastMouseX;
        const dy = e.clientY - this.lastMouseY;
        this.lastMouseX = e.clientX;
        this.lastMouseY = e.clientY;
        this.applyLookDelta(dx, dy);
      }
    });
    document.addEventListener("pointerlockchange", () => {
      this.pointerLocked = document.pointerLockElement === this.canvas;
    });
    window.addEventListener(
      "wheel",
      (e) => {
        if (this.screen !== "playing") return;
        this.camZoomFactor = Math.max(0.65, Math.min(1.55, this.camZoomFactor + e.deltaY * 8e-4));
      },
      { passive: true }
    );
    window.addEventListener("blur", () => {
      this.keys.clear();
      this.mouseDragging = false;
    });
  }
  applyLookDelta(dx, dy) {
    const sens = 24e-4 * this.settings.sensitivity;
    const invert = this.settings.invertY ? -1 : 1;
    this.camYaw -= dx * sens;
    this.camPitch = Math.max(-0.42, Math.min(1.05, this.camPitch + dy * sens * invert));
  }
  pollHardwareGamepad(dt) {
    let moveX = 0;
    let moveZ = 0;
    let sprint = false;
    if (!navigator.getGamepads) return { moveX, moveZ, sprint };
    const pads = navigator.getGamepads();
    const gp = pads && pads[0];
    if (!gp) return { moveX, moveZ, sprint };
    const dead = (v) => Math.abs(v) > 0.16 ? v : 0;
    moveX = dead(gp.axes[0] || 0);
    moveZ = dead(gp.axes[1] || 0);
    const lookX = dead(gp.axes[2] || 0);
    const lookY = dead(gp.axes[3] || 0);
    if (lookX !== 0 || lookY !== 0) {
      this.applyLookDelta(lookX * dt * 620, lookY * dt * 420);
    }
    const pressed = (idx) => Boolean(gp.buttons[idx]?.pressed);
    const justPressed = (idx) => pressed(idx) && !this.prevGamepadButtons[idx];
    sprint = pressed(4) || pressed(10);
    if (justPressed(0)) this.triggerJump();
    if (justPressed(1)) this.triggerExit();
    if (justPressed(2)) this.triggerAbility();
    if (justPressed(3) || justPressed(5)) this.triggerPossess();
    if (justPressed(9)) {
      if (this.screen === "playing") this.pauseGame();
      else if (this.screen === "paused") this.resumeGame();
    }
    this.prevGamepadButtons = gp.buttons.map((b) => Boolean(b.pressed));
    return { moveX, moveZ, sprint };
  }
  startNewGame() {
    void clearSave();
    this.cachedSave = null;
    this.ui.setHasSave(false);
    this.applySaveState(createDefaultSave());
    this.enterGameplay();
    this.ui.showToast("The Echo awakens in The Forgotten Valley.", 3.4);
  }
  continueGame() {
    if (!this.cachedSave) {
      this.startNewGame();
      return;
    }
    this.applySaveState(this.cachedSave);
    this.enterGameplay();
    this.ui.showToast("Consciousness restored.", 2.4);
  }
  applySaveState(data) {
    this.stage = data.stage;
    this.activeBody = data.activeBody;
    this.foxPassedTunnel = data.foxPassedTunnel;
    this.elapsedTime = data.elapsedTime;
    this.possessionsCount = data.possessionsCount;
    this.scentTimer = 0;
    this.foxDashTimer = 0;
    this.transition.active = false;
    this.keys.clear();
    this.world.resetWorldState(data.gateOpen, data.wallShattered);
    this.echoPos.set(
      data.positions.echo.x,
      this.world.getTerrainHeight(data.positions.echo.x, data.positions.echo.z) + 1.45,
      data.positions.echo.z
    );
    this.echoVel.set(0, 0, 0);
    this.echoYaw = 0;
    this.echoVisual.snapTrail(this.echoPos);
    for (const species of ["fox", "human", "stoneback"]) {
      const h = this.hosts[species];
      const p = data.positions[species];
      h.position.set(p.x, this.world.getTerrainHeight(p.x, p.z), p.z);
      h.velocity.set(0, 0, 0);
      h.yaw = 0;
      h.isPossessed = this.activeBody === species;
      h.setHome(h.position);
      h.root.position.copy(h.position);
    }
    this.echoVisual.setVisible(this.activeBody === "echo");
    this.camYaw = 0;
    this.camPitch = 0.24;
    this.camZoomFactor = 1;
    const cfg = BODY_CONFIGS[this.activeBody];
    this.curCamDist = cfg.cameraDistance;
    this.curCamHeight = cfg.cameraHeight;
    this.curCamFov = cfg.cameraFov;
    this.camFocusPos.copy(this.getActivePosition());
    this.ui.updateBody(this.activeBody);
    this.ui.updateStage(this.stage);
    this.ui.updateAura(this.activeBody, false);
  }
  enterGameplay() {
    this.screen = "playing";
    this.ui.setScreen("playing");
    setTouchGamepadControls(true, (dx, dy) => this.applyLookDelta(dx * 1.4, dy * 1.4));
    this.syncWindowState();
  }
  pauseGame() {
    if (this.screen !== "playing") return;
    this.screen = "paused";
    this.keys.clear();
    if (document.pointerLockElement === this.canvas) {
      document.exitPointerLock?.();
    }
    this.ui.setScreen("paused");
    setTouchGamepadControls(false);
    this.syncWindowState();
  }
  resumeGame() {
    if (this.screen !== "paused") return;
    this.screen = "playing";
    this.ui.setScreen("playing");
    setTouchGamepadControls(true, (dx, dy) => this.applyLookDelta(dx * 1.4, dy * 1.4));
    this.syncWindowState();
  }
  returnToTitle() {
    this.screen = "title";
    this.keys.clear();
    if (document.pointerLockElement === this.canvas) {
      document.exitPointerLock?.();
    }
    this.ui.setScreen("title");
    this.ui.updateAura("human", false);
    setTouchGamepadControls(false);
    this.syncWindowState();
  }
  buildSaveData() {
    return {
      schemaVersion: 1,
      stage: this.stage,
      activeBody: this.activeBody,
      gateOpen: this.world.gateOpen,
      wallShattered: this.world.wallShattered,
      foxPassedTunnel: this.foxPassedTunnel,
      elapsedTime: this.elapsedTime,
      possessionsCount: this.possessionsCount,
      positions: {
        echo: { x: this.echoPos.x, y: this.echoPos.y, z: this.echoPos.z },
        fox: { x: this.hosts.fox.position.x, y: this.hosts.fox.position.y, z: this.hosts.fox.position.z },
        human: { x: this.hosts.human.position.x, y: this.hosts.human.position.y, z: this.hosts.human.position.z },
        stoneback: { x: this.hosts.stoneback.position.x, y: this.hosts.stoneback.position.y, z: this.hosts.stoneback.position.z }
      }
    };
  }
  saveCheckpoint() {
    const snap = this.buildSaveData();
    this.cachedSave = snap;
    this.ui.setHasSave(true);
    void writeSave(snap);
  }
  getActivePosition() {
    if (this.activeBody === "echo") return this.echoPos;
    return this.hosts[this.activeBody].position;
  }
  getActiveHost() {
    if (this.activeBody === "echo") return null;
    return this.hosts[this.activeBody];
  }
  // ---------------------------------------------------------
  // POSSESSION SYSTEM (E = Possess, Q = Exit)
  // ---------------------------------------------------------
  triggerPossess() {
    if (this.screen !== "playing" || this.transition.active) return false;
    if (!this.targetedHost) return false;
    const target = this.targetedHost;
    const fromPos = this.getActivePosition().clone();
    const curHost = this.getActiveHost();
    if (curHost) {
      fromPos.y += curHost.config.height * 0.7;
      curHost.isPossessed = false;
      curHost.setHome(curHost.position);
      curHost.triggerEyeGlow(0.8);
    }
    this.echoVisual.setVisible(true);
    this.echoVisual.snapTrail(fromPos);
    this.transition = {
      active: true,
      fromPos,
      toHost: target,
      targetPos: target.position.clone().add(new THREE3.Vector3(0, target.config.height * 0.65, 0)),
      progress: 0,
      duration: 0.58
    };
    this.audio.play("possess", 0.9);
    this.possessionsCount++;
    return true;
  }
  triggerExit() {
    if (this.screen !== "playing" || this.transition.active) return false;
    const curHost = this.getActiveHost();
    if (!curHost) return false;
    const fromPos = curHost.position.clone().add(new THREE3.Vector3(0, curHost.config.height * 0.75, 0));
    const exitOffset = new THREE3.Vector3(Math.sin(this.camYaw) * 1.9, 1.5, Math.cos(this.camYaw) * 1.9);
    const dest = curHost.position.clone().add(exitOffset);
    this.world.resolveCollision(dest, BODY_CONFIGS.echo.radius, BODY_CONFIGS.echo.height, true, true);
    dest.y = this.world.getTerrainHeight(dest.x, dest.z) + 1.45;
    curHost.isPossessed = false;
    curHost.velocity.set(0, 0, 0);
    curHost.setHome(curHost.position);
    curHost.triggerEyeGlow(0.9);
    this.echoVisual.setVisible(true);
    this.echoVisual.snapTrail(fromPos);
    this.transition = {
      active: true,
      fromPos,
      toHost: null,
      targetPos: dest,
      progress: 0,
      duration: 0.42
    };
    this.scentTimer = 0;
    this.audio.play("exit", 0.85);
    return true;
  }
  completeTransition() {
    const t = this.transition;
    t.active = false;
    if (t.toHost) {
      this.activeBody = t.toHost.species;
      t.toHost.isPossessed = true;
      t.toHost.triggerEyeGlow(2.4);
      this.echoVisual.setVisible(false);
      this.ui.showToast(`Possessed ${t.toHost.config.name}`, 2.2);
      if (t.toHost.species === "fox" && this.stage === 1) {
        this.ui.showToast("Press [F] for Scent Vision & Dash to find the rocky burrow!", 3.6);
      } else if (t.toHost.species === "human" && this.stage <= 2) {
        this.stage = 2;
        this.ui.updateStage(2);
        this.ui.showToast("Approach the glowing Ancient Rune Pedestal and press [F].", 3.4);
      } else if (t.toHost.species === "stoneback" && this.stage <= 3) {
        this.stage = 3;
        this.ui.updateStage(3);
        this.ui.showToast("Face the Cracked Stone Wall and press [F] to shatter it!", 3.4);
      }
    } else {
      this.activeBody = "echo";
      this.echoPos.copy(t.targetPos);
      this.echoVel.set(0, 0, 0);
      this.echoVisual.setVisible(true);
    }
    this.ui.updateBody(this.activeBody);
    this.ui.updateAura(this.activeBody, this.scentTimer > 0);
    this.saveCheckpoint();
  }
  // ---------------------------------------------------------
  // UNIQUE BODY ABILITIES (F) & JUMP (Space)
  // ---------------------------------------------------------
  triggerJump() {
    if (this.transition.active) return;
    const cfg = BODY_CONFIGS[this.activeBody];
    if (this.activeBody === "echo") {
      this.echoVel.y = cfg.jumpVelocity;
      return;
    }
    const host = this.getActiveHost();
    if (host && host.grounded) {
      host.velocity.y = cfg.jumpVelocity;
      host.grounded = false;
    }
  }
  triggerAbility() {
    if (this.screen !== "playing" || this.transition.active) return false;
    const body = this.activeBody;
    const cfg = BODY_CONFIGS[body];
    if (this.abilityCooldowns[body] > 0) return false;
    const pos = this.getActivePosition();
    const distSanctuary = Math.hypot(
      pos.x - this.world.sanctuaryPos.x,
      pos.z - this.world.sanctuaryPos.z
    );
    if (distSanctuary < 6.2 && this.world.wallShattered) {
      this.startAwakeningCinematic();
      return true;
    }
    this.abilityCooldowns[body] = cfg.abilityCooldown;
    if (body === "echo") {
      this.audio.play("possess", 0.45, 1.35);
      this.world.triggerShockwave(pos);
      this.ui.showToast("Spirit Pulse \u2014 Follow the golden compass diamond to a living vessel.", 2.8);
      return true;
    }
    if (body === "fox") {
      const fox = this.hosts.fox;
      fox.triggerAbilityAnim(0.6);
      this.scentTimer = 9;
      this.foxDashTimer = 0.28;
      this.foxDashDir.set(-Math.sin(fox.yaw), 0, -Math.cos(fox.yaw)).normalize();
      this.audio.play("fox_ability", 0.85);
      this.ui.updateAura("fox", true);
      const distPed = Math.hypot(
        fox.position.x - this.world.runePedestalPos.x,
        fox.position.z - this.world.runePedestalPos.z
      );
      if (distPed < 4.5 && !this.world.gateOpen) {
        this.ui.showToast("Only human hands can activate this ancient mechanism! Press [E] on the Scout.", 3.4);
      } else {
        this.ui.showToast("Scent-Tracking Vision active \u2014 Follow the glowing trail!", 2.8);
      }
      return true;
    }
    if (body === "human") {
      const human = this.hosts.human;
      human.triggerAbilityAnim(0.75);
      const distPed = Math.hypot(
        human.position.x - this.world.runePedestalPos.x,
        human.position.z - this.world.runePedestalPos.z
      );
      if (distPed < 5 && !this.world.gateOpen) {
        this.world.openGate();
        this.audio.play("rune_gate", 0.95);
        this.camShake = 0.35;
        this.stage = 3;
        this.ui.updateStage(3);
        this.ui.showToast("Ancient Mechanism Activated \u2014 The Sealed Stone Gate rises!", 3.6);
        this.saveCheckpoint();
      } else {
        this.audio.play("possess", 0.4, 1.2);
        this.ui.showToast("Move closer to an ancient rune pedestal or mechanism to activate it.", 2.5);
      }
      return true;
    }
    if (body === "stoneback") {
      const sb = this.hosts.stoneback;
      sb.triggerAbilityAnim(0.85);
      this.audio.play("smash", 0.95);
      this.world.triggerShockwave(sb.position);
      this.camShake = 0.65;
      const distWall = Math.hypot(
        sb.position.x - this.world.crackedWallPos.x,
        sb.position.z - this.world.crackedWallPos.z
      );
      if (distWall < 7.2 && !this.world.wallShattered) {
        this.world.shatterCrackedWall();
        this.stage = 4;
        this.ui.updateStage(4);
        this.ui.showToast("The Cracked Stone Wall shatters! The Sanctuary of Echoes lies ahead.", 3.8);
        this.saveCheckpoint();
      } else {
        const db = Math.hypot(
          sb.position.x - this.world.boulderPos.x,
          sb.position.z - this.world.boulderPos.z
        );
        if (db < 4.5) {
          const pushX = this.world.boulderPos.x - sb.position.x;
          const pushZ = this.world.boulderPos.z - sb.position.z;
          const len = Math.max(0.01, Math.hypot(pushX, pushZ));
          this.world.boulderPos.x += pushX / len * 2.2;
          this.world.boulderPos.z += pushZ / len * 2.2;
          this.world.boulderPos.y = this.world.getTerrainHeight(this.world.boulderPos.x, this.world.boulderPos.z) + 1.05;
          this.world.boulderMesh.position.copy(this.world.boulderPos);
        }
        this.ui.showToast("Seismic Smash!", 1.5);
      }
      return true;
    }
    return false;
  }
  startAwakeningCinematic() {
    this.screen = "cinematic";
    this.stage = 5;
    this.cinematicTimer = 0;
    this.keys.clear();
    if (document.pointerLockElement === this.canvas) {
      document.exitPointerLock?.();
    }
    this.ui.setScreen("cinematic");
    setTouchGamepadControls(false);
    this.audio.play("awakening", 1);
    void clearSave();
    this.cachedSave = null;
    this.ui.setHasSave(false);
    this.syncWindowState();
  }
  // ---------------------------------------------------------
  // SIMULATION STEP
  // ---------------------------------------------------------
  step(dt) {
    this.world.update(dt, this.scentTimer > 0);
    if (this.screen === "title") {
      this.menuOrbitAngle += dt * 0.22;
      this.echoVisual.setVisible(true);
      this.echoVisual.update(dt, this.echoPos, 1.1);
      for (const h of this.hostList) {
        h.updateAutonomousAI(
          dt,
          (x, z) => this.world.getTerrainHeight(x, z),
          (p, r2, ht, cf, ie) => this.world.resolveCollision(p, r2, ht, cf, ie)
        );
        h.updateAnimation(dt, Math.hypot(h.velocity.x, h.velocity.z), false);
      }
      const r = 8.4;
      const orbitA = Math.sin(this.menuOrbitAngle) * 0.42;
      this.camera.position.set(
        this.echoPos.x + Math.sin(orbitA) * r,
        this.echoPos.y + 1.85,
        this.echoPos.z + Math.cos(orbitA) * r
      );
      this.camera.lookAt(this.echoPos.x + 0.6, this.echoPos.y + 0.45, this.echoPos.z - 8.5);
      this.updateSunShadowFocus(this.echoPos);
      return;
    }
    if (this.screen === "cinematic") {
      this.cinematicTimer += dt;
      this.world.awakeningProgress = Math.min(1, this.cinematicTimer / 3.4);
      const sp = this.world.sanctuaryPos;
      const ang = this.cinematicTimer * 0.65;
      const dist = 12 + this.cinematicTimer * 1.4;
      const height = 4.2 + this.cinematicTimer * 2.1;
      this.camera.position.set(sp.x + Math.sin(ang) * dist, sp.y + height, sp.z + Math.cos(ang) * dist);
      this.camera.lookAt(sp.x, sp.y + 3.6, sp.z);
      this.echoVisual.setVisible(true);
      this.echoVisual.update(
        dt,
        new THREE3.Vector3(sp.x, sp.y + 3.2 + this.world.awakeningProgress * 2.4, sp.z),
        1.6
      );
      if (this.cinematicTimer >= 3.8) {
        this.screen = "gameover";
        this.ui.showVictory(this.elapsedTime, this.possessionsCount);
        this.syncWindowState();
      }
      return;
    }
    if (this.screen !== "playing") {
      return;
    }
    this.elapsedTime += dt;
    this.ui.updateToast(dt);
    for (const k of ["echo", "fox", "human", "stoneback"]) {
      if (this.abilityCooldowns[k] > 0) {
        this.abilityCooldowns[k] = Math.max(0, this.abilityCooldowns[k] - dt);
      }
    }
    if (this.scentTimer > 0) {
      this.scentTimer = Math.max(0, this.scentTimer - dt);
      if (this.scentTimer <= 0) {
        this.ui.updateAura(this.activeBody, false);
      }
    }
    if (this.camShake > 0) {
      this.camShake = Math.max(0, this.camShake - dt * 1.6);
    }
    if (this.transition.active) {
      const tr = this.transition;
      tr.progress = Math.min(1, tr.progress + dt / tr.duration);
      const ease = tr.progress < 0.5 ? 2 * tr.progress * tr.progress : 1 - Math.pow(-2 * tr.progress + 2, 2) / 2;
      if (tr.toHost) {
        tr.targetPos.copy(tr.toHost.position).add(new THREE3.Vector3(0, tr.toHost.config.height * 0.65, 0));
      }
      const arcPos = new THREE3.Vector3().lerpVectors(tr.fromPos, tr.targetPos, ease);
      arcPos.y += Math.sin(tr.progress * Math.PI) * 1.6;
      this.echoVisual.update(dt, arcPos, 1.5);
      this.camFocusPos.lerp(arcPos, Math.min(1, dt * 10));
      this.updateCamera(dt);
      if (tr.progress >= 1) {
        this.completeTransition();
      }
      this.syncWindowState();
      return;
    }
    this.updatePlayerMovement(dt);
    for (const h of this.hostList) {
      if (!h.isPossessed) {
        h.updateAutonomousAI(
          dt,
          (x, z) => this.world.getTerrainHeight(x, z),
          (p, r, ht, cf, ie) => this.world.resolveCollision(p, r, ht, cf, ie)
        );
      }
      const hSpeed = Math.hypot(h.velocity.x, h.velocity.z);
      const sprinting = h.isPossessed && (this.keys.has("ShiftLeft") || this.keys.has("ShiftRight"));
      h.updateAnimation(dt, hSpeed, sprinting);
    }
    if (this.activeBody === "echo") {
      this.echoVisual.setVisible(true);
      this.echoVisual.update(dt, this.echoPos, 1);
    }
    this.updateMissionProgress();
    this.updateTargetingAndPrompts(dt);
    this.updateCamera(dt);
    this.updateSunShadowFocus(this.getActivePosition());
    const activePos = this.getActivePosition();
    const objPos = this.getCurrentObjectivePosition();
    const objAngle = Math.atan2(objPos.x - activePos.x, -(objPos.z - activePos.z));
    this.ui.updateCompass(this.camYaw, objAngle);
    const cfg = BODY_CONFIGS[this.activeBody];
    const readyFrac = 1 - this.abilityCooldowns[this.activeBody] / cfg.abilityCooldown;
    this.ui.updateAbilityCooldown(readyFrac);
    this.syncWindowState();
  }
  updatePlayerMovement(dt) {
    const cfg = BODY_CONFIGS[this.activeBody];
    const gp = this.pollHardwareGamepad(dt);
    let inX = gp.moveX;
    let inZ = gp.moveZ;
    if (this.keys.has("KeyW") || this.keys.has("ArrowUp")) inZ -= 1;
    if (this.keys.has("KeyS") || this.keys.has("ArrowDown")) inZ += 1;
    if (this.keys.has("KeyA") || this.keys.has("ArrowLeft")) inX -= 1;
    if (this.keys.has("KeyD") || this.keys.has("ArrowRight")) inX += 1;
    const inputLen = Math.hypot(inX, inZ);
    if (inputLen > 1) {
      inX /= inputLen;
      inZ /= inputLen;
    }
    const sprinting = gp.sprint || this.keys.has("ShiftLeft") || this.keys.has("ShiftRight");
    const maxSpeed = sprinting ? cfg.sprintSpeed : cfg.moveSpeed;
    this.tmpForward.set(-Math.sin(this.camYaw), 0, -Math.cos(this.camYaw));
    this.tmpRight.set(Math.cos(this.camYaw), 0, -Math.sin(this.camYaw));
    this.tmpMove.set(0, 0, 0);
    this.tmpMove.addScaledVector(this.tmpForward, -inZ);
    this.tmpMove.addScaledVector(this.tmpRight, inX);
    const isMoving = inputLen > 0.05;
    if (this.activeBody === "echo") {
      const targetVx2 = this.tmpMove.x * maxSpeed;
      const targetVz2 = this.tmpMove.z * maxSpeed;
      const blend2 = Math.min(1, dt * cfg.accel);
      this.echoVel.x += (targetVx2 - this.echoVel.x) * blend2;
      this.echoVel.z += (targetVz2 - this.echoVel.z) * blend2;
      this.echoPos.x += this.echoVel.x * dt;
      this.echoPos.z += this.echoVel.z * dt;
      this.world.resolveCollision(this.echoPos, cfg.radius, cfg.height, true, true);
      const groundY2 = Math.max(-0.35, this.world.getTerrainHeight(this.echoPos.x, this.echoPos.z));
      const desiredY = groundY2 + 1.45;
      this.echoVel.y += (desiredY - this.echoPos.y) * 9 * dt;
      this.echoVel.y *= Math.pow(0.08, dt);
      this.echoPos.y = Math.max(groundY2 + 0.65, this.echoPos.y + this.echoVel.y * dt);
      if (isMoving) {
        this.echoYaw = Math.atan2(-this.tmpMove.x, -this.tmpMove.z);
      }
      return;
    }
    const host = this.hosts[this.activeBody];
    let targetVx = this.tmpMove.x * maxSpeed;
    let targetVz = this.tmpMove.z * maxSpeed;
    if (this.activeBody === "fox" && this.foxDashTimer > 0) {
      this.foxDashTimer = Math.max(0, this.foxDashTimer - dt);
      targetVx = this.foxDashDir.x * 20.5;
      targetVz = this.foxDashDir.z * 20.5;
    }
    const blend = Math.min(1, dt * (host.grounded ? cfg.accel : cfg.accel * 0.35));
    host.velocity.x += (targetVx - host.velocity.x) * blend;
    host.velocity.z += (targetVz - host.velocity.z) * blend;
    host.position.x += host.velocity.x * dt;
    host.position.z += host.velocity.z * dt;
    this.world.resolveCollision(
      host.position,
      cfg.radius,
      cfg.height,
      false,
      false,
      this.activeBody === "stoneback"
    );
    const groundY = this.world.getTerrainHeight(host.position.x, host.position.z);
    host.velocity.y -= cfg.gravity * dt;
    host.position.y += host.velocity.y * dt;
    if (host.position.y <= groundY) {
      if (!host.grounded && host.velocity.y < -3.5) {
        host.triggerLanding();
        this.audio.playFootstep(this.activeBody, true);
        if (this.activeBody === "stoneback") this.camShake = Math.max(this.camShake, 0.25);
      }
      host.position.y = groundY;
      host.velocity.y = 0;
      host.grounded = true;
    } else if (host.position.y > groundY + 0.18) {
      host.grounded = false;
    }
    if (isMoving) {
      const targetYaw = Math.atan2(-this.tmpMove.x, -this.tmpMove.z);
      let diff = targetYaw - host.yaw;
      while (diff > Math.PI) diff -= Math.PI * 2;
      while (diff < -Math.PI) diff += Math.PI * 2;
      host.yaw += diff * Math.min(1, dt * cfg.turnSpeed);
    }
    const speed = Math.hypot(host.velocity.x, host.velocity.z);
    if (host.grounded && speed > 0.8) {
      const interval = cfg.stepInterval / (sprinting ? 1.28 : 1);
      this.stepTimer += dt;
      if (this.stepTimer >= interval) {
        this.stepTimer = 0;
        this.audio.playFootstep(this.activeBody, sprinting);
        if (this.activeBody === "stoneback") {
          this.camShake = Math.max(this.camShake, sprinting ? 0.16 : 0.09);
        }
      }
    } else {
      this.stepTimer = cfg.stepInterval * 0.6;
    }
  }
  updateMissionProgress() {
    const pos = this.getActivePosition();
    if (this.stage === 1 && !this.foxPassedTunnel && pos.z < 0.5) {
      this.foxPassedTunnel = true;
      this.stage = 2;
      this.ui.updateStage(2);
      this.ui.showToast("You slipped through the hidden burrow! Find the Human Scout in the ruins.", 3.6);
      this.saveCheckpoint();
    }
  }
  updateTargetingAndPrompts(dt) {
    const activePos = this.getActivePosition();
    const camDir = new THREE3.Vector3();
    this.camera.getWorldDirection(camDir);
    let bestHost = null;
    let bestScore = Infinity;
    for (const h of this.hostList) {
      if (h.isPossessed) {
        h.setTargeted(false, dt);
        continue;
      }
      const dist = activePos.distanceTo(h.position);
      if (dist <= 10.5) {
        const toHost = h.position.clone().sub(this.camera.position).normalize();
        const dot = camDir.dot(toHost);
        if (dot > 0.32 || dist < 4.5) {
          const score = dist - dot * 3.5;
          if (score < bestScore) {
            bestScore = score;
            bestHost = h;
          }
        }
      }
      h.setTargeted(false, dt);
    }
    this.targetedHost = bestHost;
    if (bestHost) {
      bestHost.setTargeted(true, dt);
      this.ui.setContextPrompt("E", `Possess ${bestHost.config.name}`);
      return;
    }
    if (this.activeBody === "human" && !this.world.gateOpen) {
      if (Math.hypot(activePos.x - this.world.runePedestalPos.x, activePos.z - this.world.runePedestalPos.z) < 5) {
        this.ui.setContextPrompt("F", "Activate Ancient Rune Mechanism");
        return;
      }
    }
    if (this.activeBody === "stoneback" && !this.world.wallShattered) {
      if (Math.hypot(activePos.x - this.world.crackedWallPos.x, activePos.z - this.world.crackedWallPos.z) < 7.2) {
        this.ui.setContextPrompt("F", "Shatter Cracked Stone Wall");
        return;
      }
    }
    if (this.world.wallShattered) {
      if (Math.hypot(activePos.x - this.world.sanctuaryPos.x, activePos.z - this.world.sanctuaryPos.z) < 6.2) {
        this.ui.setContextPrompt("F", "Awaken the Sanctuary");
        return;
      }
    }
    this.ui.setContextPrompt(null, null);
  }
  updateCamera(dt) {
    const cfg = BODY_CONFIGS[this.activeBody];
    const desiredDist = Math.max(
      cfg.cameraMinDist,
      Math.min(cfg.cameraMaxDist, cfg.cameraDistance * this.camZoomFactor)
    );
    const lerpRate = Math.min(1, dt * 6.5);
    this.curCamDist += (desiredDist - this.curCamDist) * lerpRate;
    this.curCamHeight += (cfg.cameraHeight - this.curCamHeight) * lerpRate;
    if (Math.abs(this.curCamFov - cfg.cameraFov) > 0.05) {
      this.curCamFov += (cfg.cameraFov - this.curCamFov) * lerpRate;
      this.camera.fov = this.curCamFov;
      this.camera.updateProjectionMatrix();
    }
    if (!this.transition.active) {
      const p = this.getActivePosition();
      this.tmpCamTarget.set(p.x, p.y + this.curCamHeight, p.z);
      this.camFocusPos.lerp(this.tmpCamTarget, Math.min(1, dt * 12));
    }
    const cosPitch = Math.cos(this.camPitch);
    const sinPitch = Math.sin(this.camPitch);
    const offsetX = Math.sin(this.camYaw) * cosPitch * this.curCamDist;
    const offsetY = sinPitch * this.curCamDist;
    const offsetZ = Math.cos(this.camYaw) * cosPitch * this.curCamDist;
    this.tmpCamDesired.set(
      this.camFocusPos.x + offsetX,
      this.camFocusPos.y + offsetY,
      this.camFocusPos.z + offsetZ
    );
    this.tmpRayDir.subVectors(this.tmpCamDesired, this.camFocusPos);
    const desiredLen = this.tmpRayDir.length();
    let finalDist = desiredLen;
    if (desiredLen > 0.1) {
      this.tmpRayDir.divideScalar(desiredLen);
      this.cameraRaycaster.set(this.camFocusPos, this.tmpRayDir);
      this.cameraRaycaster.near = 0.25;
      this.cameraRaycaster.far = desiredLen;
      const hits = this.cameraRaycaster.intersectObjects(this.world.cameraRayMeshes, false);
      if (hits.length > 0 && hits[0].distance < finalDist) {
        finalDist = Math.max(1.25, hits[0].distance - 0.35);
      }
    }
    this.camera.position.copy(this.camFocusPos).addScaledVector(this.tmpRayDir, finalDist);
    const camGround = this.world.getTerrainHeight(this.camera.position.x, this.camera.position.z) + 0.45;
    if (this.camera.position.y < camGround) {
      this.camera.position.y = camGround;
    }
    if (this.camShake > 5e-3) {
      const s = this.camShake * 0.22;
      this.camera.position.x += (Math.random() - 0.5) * s;
      this.camera.position.y += (Math.random() - 0.5) * s;
    }
    this.camera.lookAt(this.camFocusPos);
  }
  updateSunShadowFocus(pos) {
    this.sunLight.position.set(pos.x + 26, pos.y + 42, pos.z + 22);
    this.sunLight.target.position.copy(pos);
    this.sunLight.target.updateMatrixWorld();
  }
  getCurrentObjectivePosition() {
    if (this.stage === 1) {
      return this.activeBody === "fox" ? this.world.foxTunnelEntrance : this.hosts.fox.position;
    }
    if (this.stage === 2) {
      return this.activeBody === "human" ? this.world.runePedestalPos : this.hosts.human.position;
    }
    if (this.stage === 3) {
      return this.activeBody === "stoneback" ? this.world.crackedWallPos : this.hosts.stoneback.position;
    }
    return this.world.sanctuaryPos;
  }
  // ---------------------------------------------------------
  // DETERMINISTIC DEBUG / PLAYTEST HANDLE (window.game)
  // ---------------------------------------------------------
  syncWindowState() {
    if (!window.game) return;
    const p = this.getActivePosition();
    const yaw = this.activeBody === "echo" ? this.echoYaw : this.hosts[this.activeBody].yaw;
    window.game.state = {
      screen: this.screen,
      score: (this.stage - 1) * 250 + this.possessionsCount * 50,
      lives: 1,
      stage: this.stage,
      activeBody: this.activeBody,
      gateOpen: this.world.gateOpen,
      wallShattered: this.world.wallShattered,
      scentActive: this.scentTimer > 0,
      possessing: this.transition.active,
      targetHost: this.targetedHost ? this.targetedHost.species : null,
      player: {
        x: Math.round(p.x * 100) / 100,
        y: Math.round(p.y * 100) / 100,
        z: Math.round(p.z * 100) / 100,
        yaw: Math.round(yaw * 100) / 100
      }
    };
  }
  registerWindowHandle() {
    const handle = {
      state: {
        screen: "title",
        score: 0,
        lives: 1,
        stage: 1,
        activeBody: "echo",
        gateOpen: false,
        wallShattered: false,
        scentActive: false,
        possessing: false,
        targetHost: null,
        player: { x: 0, y: 1.8, z: 42, yaw: 0 }
      },
      sim: (seconds) => {
        const steps = Math.max(1, Math.round(seconds * 60));
        const dt = seconds / steps;
        for (let i = 0; i < steps; i++) {
          this.step(dt);
        }
        this.renderer.render(this.scene, this.camera);
      },
      pause: () => this.pauseGame(),
      resume: () => this.resumeGame(),
      startNewGame: () => this.startNewGame(),
      teleportToStage: (stage) => {
        if (this.screen === "title") this.startNewGame();
        this.stage = stage;
        this.ui.updateStage(stage);
        if (stage === 1) {
          this.echoPos.set(2.5, this.world.getTerrainHeight(2.5, 29) + 1.45, 29);
          this.activeBody = "echo";
          this.hosts.fox.isPossessed = false;
          this.camYaw = 0;
        } else if (stage === 2) {
          this.foxPassedTunnel = true;
          this.activeBody = "human";
          this.hosts.fox.isPossessed = false;
          this.hosts.human.isPossessed = true;
          this.hosts.stoneback.isPossessed = false;
          this.hosts.human.position.set(11, this.world.getTerrainHeight(11, -13.5), -13.5);
          this.echoVisual.setVisible(false);
          this.camYaw = 0.6;
        } else if (stage === 3) {
          this.foxPassedTunnel = true;
          this.world.openGate();
          this.activeBody = "stoneback";
          this.hosts.fox.isPossessed = false;
          this.hosts.human.isPossessed = false;
          this.hosts.stoneback.isPossessed = true;
          this.hosts.stoneback.position.set(-13, this.world.getTerrainHeight(-13, -43.5), -43.5);
          this.echoVisual.setVisible(false);
          this.camYaw = 0.1;
        } else if (stage === 4) {
          this.foxPassedTunnel = true;
          this.world.openGate();
          this.world.shatterCrackedWall();
          this.activeBody = "stoneback";
          this.hosts.stoneback.isPossessed = true;
          this.hosts.stoneback.position.set(-16, this.world.getTerrainHeight(-16, -61.5), -61.5);
          this.echoVisual.setVisible(false);
          this.camYaw = 0;
        }
        this.ui.updateBody(this.activeBody);
        this.ui.updateAura(this.activeBody, false);
        this.step(0.016);
        this.renderer.render(this.scene, this.camera);
      },
      triggerPossess: () => this.triggerPossess(),
      triggerExit: () => this.triggerExit(),
      triggerAbility: () => this.triggerAbility()
    };
    window.game = handle;
    this.syncWindowState();
  }
  dispose() {
    cancelAnimationFrame(this.rafId);
    this.unsubscribeAutoSave();
  }
};

// src/main.ts
var canvas = document.getElementById("game-canvas");
if (!canvas) {
  throw new Error("Missing #game-canvas element");
}
var game = new VesselGame(canvas);
var onResize = () => game.handleResize();
window.addEventListener("resize", onResize);
canvas.addEventListener("webglcontextlost", (e) => {
  e.preventDefault();
});
game.startLoop();
//# sourceMappingURL=data:application/json;base64,ewogICJ2ZXJzaW9uIjogMywKICAic291cmNlcyI6IFsiLi4vc3JjL2dhbWUudHMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9CVkguanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9Db25zdGFudHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvdXRpbHMvQXJyYXlCb3hVdGlsaXRpZXMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9idWlsZC9jb21wdXRlQm91bmRzVXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9idWlsZC9zcGxpdFV0aWxzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvYnVpbGQvc29ydFV0aWxzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvYnVpbGQvYnVpbGRUcmVlLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9zaGFwZWNhc3QuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvdXRpbHMvUHJpbWl0aXZlUG9vbC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL3V0aWxzL0J1ZmZlclN0YWNrLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9idmhjYXN0LmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvQlZIVHJhdmVyc2FsSGVscGVyLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvR2VvbWV0cnlCVkguanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvdXRpbHMvQnVmZmVyVXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9idWlsZC9nZW9tZXRyeVV0aWxzLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvTWVzaEJWSC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9tYXRoL09yaWVudGVkQm94LmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL21hdGgvU2VwYXJhdGluZ0F4aXNCb3VuZHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvbWF0aC9FeHRlbmRlZFRyaWFuZ2xlLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL21hdGgvTWF0aFV0aWxpdGllcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9FeHRlbmRlZFRyaWFuZ2xlUG9vbC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvY2xvc2VzdFBvaW50VG9Qb2ludC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9UaHJlZVJheUludGVyc2VjdFV0aWxpdGllcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL3V0aWxzL2l0ZXJhdGlvblV0aWxzLmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvcmVmaXQuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvdXRpbHMvaW50ZXJzZWN0VXRpbHMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvY29yZS9jYXN0L3JheWNhc3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9yYXljYXN0Rmlyc3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9pbnRlcnNlY3RzR2VvbWV0cnkuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9jbG9zZXN0UG9pbnRUb0dlb21ldHJ5LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvcmVmaXRfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzIiwgIi4uLy4uL2hvbWUvc2FuZGJveC9ub2RlX21vZHVsZXMvdGhyZWUtbWVzaC1idmgvc3JjL2NvcmUvY2FzdC9yYXljYXN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvcmF5Y2FzdEZpcnN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvaW50ZXJzZWN0c0dlb21ldHJ5X2luZGlyZWN0LmdlbmVyYXRlZC5qcyIsICIuLi8uLi9ob21lL3NhbmRib3gvbm9kZV9tb2R1bGVzL3RocmVlLW1lc2gtYnZoL3NyYy9jb3JlL2Nhc3QvY2xvc2VzdFBvaW50VG9HZW9tZXRyeV9pbmRpcmVjdC5nZW5lcmF0ZWQuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvdXRpbHMvR2VvbWV0cnlSYXlJbnRlcnNlY3RVdGlsaXRpZXMuanMiLCAiLi4vLi4vaG9tZS9zYW5kYm94L25vZGVfbW9kdWxlcy90aHJlZS1tZXNoLWJ2aC9zcmMvdXRpbHMvRXh0ZW5zaW9uVXRpbGl0aWVzLmpzIiwgIi4uL3NyYy9hdWRpby50cyIsICIuLi9zcmMvYm9kaWVzLnRzIiwgIi4uL3NyYy9wbGF0Zm9ybS50cyIsICIuLi9zcmMvdWkudHMiLCAiLi4vc3JjL3dvcmxkLnRzIiwgIi4uL3NyYy9tYWluLnRzIl0sCiAgInNvdXJjZXNDb250ZW50IjogWyJpbXBvcnQgKiBhcyBUSFJFRSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBHTFRGTG9hZGVyIH0gZnJvbSAndGhyZWUvYWRkb25zL2xvYWRlcnMvR0xURkxvYWRlci5qcyc7XG5pbXBvcnQgeyBhY2NlbGVyYXRlZFJheWNhc3QsIGNvbXB1dGVCb3VuZHNUcmVlLCBkaXNwb3NlQm91bmRzVHJlZSB9IGZyb20gJ3RocmVlLW1lc2gtYnZoJztcbmltcG9ydCB7IEF1ZGlvU3lzdGVtIH0gZnJvbSAnLi9hdWRpbyc7XG5pbXBvcnQgeyBCT0RZX0NPTkZJR1MsIEVjaG9WaXN1YWwsIEhvc3RFbnRpdHkgfSBmcm9tICcuL2JvZGllcyc7XG5pbXBvcnQge1xuICBjbGVhclNhdmUsXG4gIGNyZWF0ZURlZmF1bHRTYXZlLFxuICBERUZBVUxUX1BPU0lUSU9OUyxcbiAgREVGQVVMVF9TRVRUSU5HUyxcbiAgbG9hZFNhdmUsXG4gIGxvYWRTZXR0aW5ncyxcbiAgcmVnaXN0ZXJBdXRvU2F2ZSxcbiAgc2F2ZVNldHRpbmdzLFxuICBzZXRUb3VjaEdhbWVwYWRDb250cm9scyxcbiAgd3JpdGVTYXZlLFxufSBmcm9tICcuL3BsYXRmb3JtJztcbmltcG9ydCB0eXBlIHtcbiAgQm9keVNwZWNpZXMsXG4gIEdhbWVIYW5kbGUsXG4gIEdhbWVTY3JlZW4sXG4gIEdhbWVTZXR0aW5ncyxcbiAgR2FtZVN0YXRlU25hcHNob3QsXG4gIE1pc3Npb25TdGFnZSxcbiAgU2F2ZURhdGEsXG59IGZyb20gJy4vdHlwZXMnO1xuaW1wb3J0IHsgR2FtZVVJIH0gZnJvbSAnLi91aSc7XG5pbXBvcnQgeyBGb3Jnb3R0ZW5WYWxsZXlXb3JsZCB9IGZyb20gJy4vd29ybGQnO1xuXG4vLyBFbmFibGUgQlZILWFjY2VsZXJhdGVkIHJheWNhc3RpbmcgZ2xvYmFsbHkgZm9yIGZhc3QgY2FtZXJhIGNvbGxpc2lvbiBjaGVja3NcblRIUkVFLkJ1ZmZlckdlb21ldHJ5LnByb3RvdHlwZS5jb21wdXRlQm91bmRzVHJlZSA9IGNvbXB1dGVCb3VuZHNUcmVlO1xuVEhSRUUuQnVmZmVyR2VvbWV0cnkucHJvdG90eXBlLmRpc3Bvc2VCb3VuZHNUcmVlID0gZGlzcG9zZUJvdW5kc1RyZWU7XG5USFJFRS5NZXNoLnByb3RvdHlwZS5yYXljYXN0ID0gYWNjZWxlcmF0ZWRSYXljYXN0O1xuXG5pbnRlcmZhY2UgUG9zc2Vzc2lvblRyYW5zaXRpb24ge1xuICBhY3RpdmU6IGJvb2xlYW47XG4gIGZyb21Qb3M6IFRIUkVFLlZlY3RvcjM7XG4gIHRvSG9zdDogSG9zdEVudGl0eSB8IG51bGw7IC8vIG51bGwgPSBleGl0aW5nIHRvIEVjaG9cbiAgdGFyZ2V0UG9zOiBUSFJFRS5WZWN0b3IzO1xuICBwcm9ncmVzczogbnVtYmVyO1xuICBkdXJhdGlvbjogbnVtYmVyO1xufVxuXG5leHBvcnQgY2xhc3MgVmVzc2VsR2FtZSB7XG4gIHByaXZhdGUgY2FudmFzOiBIVE1MQ2FudmFzRWxlbWVudDtcbiAgcHJpdmF0ZSByZW5kZXJlcjogVEhSRUUuV2ViR0xSZW5kZXJlcjtcbiAgcHJpdmF0ZSBzY2VuZTogVEhSRUUuU2NlbmU7XG4gIHByaXZhdGUgY2FtZXJhOiBUSFJFRS5QZXJzcGVjdGl2ZUNhbWVyYTtcbiAgcHJpdmF0ZSBzdW5MaWdodDogVEhSRUUuRGlyZWN0aW9uYWxMaWdodDtcbiAgcHJpdmF0ZSB0aW1lciA9IG5ldyBUSFJFRS5UaW1lcigpO1xuXG4gIHByaXZhdGUgd29ybGQ6IEZvcmdvdHRlblZhbGxleVdvcmxkO1xuICBwcml2YXRlIGVjaG9WaXN1YWw6IEVjaG9WaXN1YWw7XG4gIHByaXZhdGUgaG9zdHM6IFJlY29yZDxFeGNsdWRlPEJvZHlTcGVjaWVzLCAnZWNobyc+LCBIb3N0RW50aXR5PjtcbiAgcHJpdmF0ZSBob3N0TGlzdDogSG9zdEVudGl0eVtdO1xuXG4gIHByaXZhdGUgYXVkaW86IEF1ZGlvU3lzdGVtO1xuICBwcml2YXRlIHVpOiBHYW1lVUk7XG4gIHByaXZhdGUgc2V0dGluZ3M6IEdhbWVTZXR0aW5ncyA9IHsgLi4uREVGQVVMVF9TRVRUSU5HUyB9O1xuICBwcml2YXRlIGNhY2hlZFNhdmU6IFNhdmVEYXRhIHwgbnVsbCA9IG51bGw7XG4gIHByaXZhdGUgdW5zdWJzY3JpYmVBdXRvU2F2ZTogKCkgPT4gdm9pZCA9ICgpID0+IHt9O1xuXG4gIC8vIENvcmUgZ2FtZSBzdGF0ZVxuICBwcml2YXRlIHNjcmVlbjogR2FtZVNjcmVlbiA9ICd0aXRsZSc7XG4gIHByaXZhdGUgc3RhZ2U6IE1pc3Npb25TdGFnZSA9IDE7XG4gIHByaXZhdGUgYWN0aXZlQm9keTogQm9keVNwZWNpZXMgPSAnZWNobyc7XG4gIHByaXZhdGUgZm94UGFzc2VkVHVubmVsID0gZmFsc2U7XG4gIHByaXZhdGUgZWxhcHNlZFRpbWUgPSAwO1xuICBwcml2YXRlIHBvc3Nlc3Npb25zQ291bnQgPSAwO1xuXG4gIC8vIEFjdGl2ZSBFY2hvIHBoeXNpY2FsIHBvc2l0aW9uICYgdmVsb2NpdHkgKHdoZW4gaW4gc3Bpcml0dWFsIGZvcm0pXG4gIHByaXZhdGUgZWNob1BvcyA9IG5ldyBUSFJFRS5WZWN0b3IzKFxuICAgIERFRkFVTFRfUE9TSVRJT05TLmVjaG8ueCxcbiAgICBERUZBVUxUX1BPU0lUSU9OUy5lY2hvLnksXG4gICAgREVGQVVMVF9QT1NJVElPTlMuZWNoby56XG4gICk7XG4gIHByaXZhdGUgZWNob1ZlbCA9IG5ldyBUSFJFRS5WZWN0b3IzKCk7XG4gIHByaXZhdGUgZWNob1lhdyA9IDA7XG5cbiAgLy8gQWJpbGl0eSAmIEZYIHN0YXRlXG4gIHByaXZhdGUgYWJpbGl0eUNvb2xkb3duczogUmVjb3JkPEJvZHlTcGVjaWVzLCBudW1iZXI+ID0ge1xuICAgIGVjaG86IDAsXG4gICAgZm94OiAwLFxuICAgIGh1bWFuOiAwLFxuICAgIHN0b25lYmFjazogMCxcbiAgfTtcbiAgcHJpdmF0ZSBzY2VudFRpbWVyID0gMDtcbiAgcHJpdmF0ZSBmb3hEYXNoVGltZXIgPSAwO1xuICBwcml2YXRlIGZveERhc2hEaXIgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICBwcml2YXRlIHN0ZXBUaW1lciA9IDA7XG5cbiAgLy8gUG9zc2Vzc2lvbiB0YXJnZXRpbmcgJiB0cmFuc2l0aW9uXG4gIHByaXZhdGUgdGFyZ2V0ZWRIb3N0OiBIb3N0RW50aXR5IHwgbnVsbCA9IG51bGw7XG4gIHByaXZhdGUgdHJhbnNpdGlvbjogUG9zc2Vzc2lvblRyYW5zaXRpb24gPSB7XG4gICAgYWN0aXZlOiBmYWxzZSxcbiAgICBmcm9tUG9zOiBuZXcgVEhSRUUuVmVjdG9yMygpLFxuICAgIHRvSG9zdDogbnVsbCxcbiAgICB0YXJnZXRQb3M6IG5ldyBUSFJFRS5WZWN0b3IzKCksXG4gICAgcHJvZ3Jlc3M6IDAsXG4gICAgZHVyYXRpb246IDAuNjIsXG4gIH07XG5cbiAgLy8gQ2FtZXJhIHN0YXRlXG4gIHByaXZhdGUgY2FtWWF3ID0gMDtcbiAgcHJpdmF0ZSBjYW1QaXRjaCA9IDAuMjQ7XG4gIHByaXZhdGUgY2FtWm9vbUZhY3RvciA9IDEuMDtcbiAgcHJpdmF0ZSBjdXJDYW1EaXN0ID0gNC44O1xuICBwcml2YXRlIGN1ckNhbUhlaWdodCA9IDEuNTtcbiAgcHJpdmF0ZSBjdXJDYW1Gb3YgPSA2MDtcbiAgcHJpdmF0ZSBjYW1Gb2N1c1BvcyA9IG5ldyBUSFJFRS5WZWN0b3IzKDAsIDIsIDQyKTtcbiAgcHJpdmF0ZSBjYW1TaGFrZSA9IDA7XG4gIHByaXZhdGUgY2FtZXJhUmF5Y2FzdGVyID0gbmV3IFRIUkVFLlJheWNhc3RlcigpO1xuICBwcml2YXRlIG1lbnVPcmJpdEFuZ2xlID0gMDtcbiAgcHJpdmF0ZSBjaW5lbWF0aWNUaW1lciA9IDA7XG5cbiAgLy8gSW5wdXQgc3RhdGVcbiAgcHJpdmF0ZSBrZXlzID0gbmV3IFNldDxzdHJpbmc+KCk7XG4gIHByaXZhdGUgcG9pbnRlckxvY2tlZCA9IGZhbHNlO1xuICBwcml2YXRlIG1vdXNlRHJhZ2dpbmcgPSBmYWxzZTtcbiAgcHJpdmF0ZSBsYXN0TW91c2VYID0gMDtcbiAgcHJpdmF0ZSBsYXN0TW91c2VZID0gMDtcbiAgcHJpdmF0ZSBwcmV2R2FtZXBhZEJ1dHRvbnM6IGJvb2xlYW5bXSA9IFtdO1xuXG4gIC8vIFJldXNhYmxlIG1hdGggdmVjdG9yc1xuICBwcml2YXRlIHRtcEZvcndhcmQgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICBwcml2YXRlIHRtcFJpZ2h0ID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgcHJpdmF0ZSB0bXBNb3ZlID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgcHJpdmF0ZSB0bXBDYW1UYXJnZXQgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICBwcml2YXRlIHRtcENhbURlc2lyZWQgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICBwcml2YXRlIHRtcFJheURpciA9IG5ldyBUSFJFRS5WZWN0b3IzKCk7XG5cbiAgcHJpdmF0ZSBhc3NldHNSZWFkeSA9IGZhbHNlO1xuICBwcml2YXRlIHJhZklkID0gMDtcblxuICBjb25zdHJ1Y3RvcihjYW52YXM6IEhUTUxDYW52YXNFbGVtZW50KSB7XG4gICAgdGhpcy5jYW52YXMgPSBjYW52YXM7XG5cbiAgICAvLyBSZW5kZXJlclxuICAgIHRoaXMucmVuZGVyZXIgPSBuZXcgVEhSRUUuV2ViR0xSZW5kZXJlcih7IGNhbnZhcywgYW50aWFsaWFzOiB0cnVlLCBwb3dlclByZWZlcmVuY2U6ICdoaWdoLXBlcmZvcm1hbmNlJyB9KTtcbiAgICB0aGlzLnJlbmRlcmVyLnNldFBpeGVsUmF0aW8oTWF0aC5taW4od2luZG93LmRldmljZVBpeGVsUmF0aW8gfHwgMSwgMikpO1xuICAgIHRoaXMucmVuZGVyZXIub3V0cHV0Q29sb3JTcGFjZSA9IFRIUkVFLlNSR0JDb2xvclNwYWNlO1xuICAgIHRoaXMucmVuZGVyZXIudG9uZU1hcHBpbmcgPSBUSFJFRS5BQ0VTRmlsbWljVG9uZU1hcHBpbmc7XG4gICAgdGhpcy5yZW5kZXJlci50b25lTWFwcGluZ0V4cG9zdXJlID0gMS4wODtcbiAgICB0aGlzLnJlbmRlcmVyLnNoYWRvd01hcC5lbmFibGVkID0gdHJ1ZTtcbiAgICB0aGlzLnJlbmRlcmVyLnNoYWRvd01hcC50eXBlID0gVEhSRUUuUENGU2hhZG93TWFwO1xuXG4gICAgLy8gU2NlbmUgJiBTdW5saXQgRW1lcmFsZCBWYWxsZXkgQXRtb3NwaGVyZVxuICAgIHRoaXMuc2NlbmUgPSBuZXcgVEhSRUUuU2NlbmUoKTtcbiAgICB0aGlzLnNjZW5lLmJhY2tncm91bmQgPSBuZXcgVEhSRUUuQ29sb3IoMHg5MGNmZDQpO1xuICAgIHRoaXMuc2NlbmUuZm9nID0gbmV3IFRIUkVFLkZvZ0V4cDIoMHg5OWNjYjksIDAuMDA3OCk7XG5cbiAgICAvLyBDYW1lcmFcbiAgICB0aGlzLmNhbWVyYSA9IG5ldyBUSFJFRS5QZXJzcGVjdGl2ZUNhbWVyYSg2MCwgMTYgLyA5LCAwLjE1LCAyMjApO1xuXG4gICAgLy8gUGh5c2ljYWwtdW5pdCBMaWdodHNcbiAgICBjb25zdCBoZW1pID0gbmV3IFRIUkVFLkhlbWlzcGhlcmVMaWdodCgweGIyZWNmZiwgMHgyZTU0MzQsIDEuNDUpO1xuICAgIHRoaXMuc2NlbmUuYWRkKGhlbWkpO1xuXG4gICAgdGhpcy5zdW5MaWdodCA9IG5ldyBUSFJFRS5EaXJlY3Rpb25hbExpZ2h0KDB4ZmZmMWQyLCAyLjg1KTtcbiAgICB0aGlzLnN1bkxpZ2h0LnBvc2l0aW9uLnNldCgyOCwgNDYsIDI2KTtcbiAgICB0aGlzLnN1bkxpZ2h0LmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuc3VuTGlnaHQuc2hhZG93Lm1hcFNpemUuc2V0KDIwNDgsIDIwNDgpO1xuICAgIHRoaXMuc3VuTGlnaHQuc2hhZG93LmNhbWVyYS5uZWFyID0gNDtcbiAgICB0aGlzLnN1bkxpZ2h0LnNoYWRvdy5jYW1lcmEuZmFyID0gMTIwO1xuICAgIGNvbnN0IGQgPSAyODtcbiAgICB0aGlzLnN1bkxpZ2h0LnNoYWRvdy5jYW1lcmEubGVmdCA9IC1kO1xuICAgIHRoaXMuc3VuTGlnaHQuc2hhZG93LmNhbWVyYS5yaWdodCA9IGQ7XG4gICAgdGhpcy5zdW5MaWdodC5zaGFkb3cuY2FtZXJhLnRvcCA9IGQ7XG4gICAgdGhpcy5zdW5MaWdodC5zaGFkb3cuY2FtZXJhLmJvdHRvbSA9IC1kO1xuICAgIHRoaXMuc3VuTGlnaHQuc2hhZG93LmJpYXMgPSAtMC4wMDA1O1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuc3VuTGlnaHQpO1xuICAgIHRoaXMuc2NlbmUuYWRkKHRoaXMuc3VuTGlnaHQudGFyZ2V0KTtcblxuICAgIC8vIFdvcmxkICYgRW50aXRpZXNcbiAgICB0aGlzLndvcmxkID0gbmV3IEZvcmdvdHRlblZhbGxleVdvcmxkKHRoaXMuc2NlbmUpO1xuICAgIHRoaXMuZWNob1Zpc3VhbCA9IG5ldyBFY2hvVmlzdWFsKHRoaXMuc2NlbmUpO1xuXG4gICAgY29uc3QgZm94U3Bhd24gPSBuZXcgVEhSRUUuVmVjdG9yMyhcbiAgICAgIERFRkFVTFRfUE9TSVRJT05TLmZveC54LFxuICAgICAgdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KERFRkFVTFRfUE9TSVRJT05TLmZveC54LCBERUZBVUxUX1BPU0lUSU9OUy5mb3gueiksXG4gICAgICBERUZBVUxUX1BPU0lUSU9OUy5mb3guelxuICAgICk7XG4gICAgY29uc3QgaHVtYW5TcGF3biA9IG5ldyBUSFJFRS5WZWN0b3IzKFxuICAgICAgREVGQVVMVF9QT1NJVElPTlMuaHVtYW4ueCxcbiAgICAgIHRoaXMud29ybGQuZ2V0VGVycmFpbkhlaWdodChERUZBVUxUX1BPU0lUSU9OUy5odW1hbi54LCBERUZBVUxUX1BPU0lUSU9OUy5odW1hbi56KSxcbiAgICAgIERFRkFVTFRfUE9TSVRJT05TLmh1bWFuLnpcbiAgICApO1xuICAgIGNvbnN0IHN0b25lU3Bhd24gPSBuZXcgVEhSRUUuVmVjdG9yMyhcbiAgICAgIERFRkFVTFRfUE9TSVRJT05TLnN0b25lYmFjay54LFxuICAgICAgdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KERFRkFVTFRfUE9TSVRJT05TLnN0b25lYmFjay54LCBERUZBVUxUX1BPU0lUSU9OUy5zdG9uZWJhY2sueiksXG4gICAgICBERUZBVUxUX1BPU0lUSU9OUy5zdG9uZWJhY2suelxuICAgICk7XG5cbiAgICB0aGlzLmhvc3RzID0ge1xuICAgICAgZm94OiBuZXcgSG9zdEVudGl0eSgnZm94JywgZm94U3Bhd24pLFxuICAgICAgaHVtYW46IG5ldyBIb3N0RW50aXR5KCdodW1hbicsIGh1bWFuU3Bhd24pLFxuICAgICAgc3RvbmViYWNrOiBuZXcgSG9zdEVudGl0eSgnc3RvbmViYWNrJywgc3RvbmVTcGF3biksXG4gICAgfTtcbiAgICB0aGlzLmhvc3RMaXN0ID0gW3RoaXMuaG9zdHMuZm94LCB0aGlzLmhvc3RzLmh1bWFuLCB0aGlzLmhvc3RzLnN0b25lYmFja107XG4gICAgZm9yIChjb25zdCBoIG9mIHRoaXMuaG9zdExpc3QpIHtcbiAgICAgIHRoaXMuc2NlbmUuYWRkKGgucm9vdCk7XG4gICAgfVxuXG4gICAgdGhpcy5lY2hvUG9zLnkgPSB0aGlzLndvcmxkLmdldFRlcnJhaW5IZWlnaHQodGhpcy5lY2hvUG9zLngsIHRoaXMuZWNob1Bvcy56KSArIDEuNDU7XG4gICAgdGhpcy5lY2hvVmlzdWFsLnNuYXBUcmFpbCh0aGlzLmVjaG9Qb3MpO1xuXG4gICAgLy8gQXVkaW8gJiBVSVxuICAgIHRoaXMuYXVkaW8gPSBuZXcgQXVkaW9TeXN0ZW0odGhpcy5zZXR0aW5ncyk7XG4gICAgdGhpcy51aSA9IG5ldyBHYW1lVUkodGhpcy5zZXR0aW5ncywge1xuICAgICAgb25OZXdHYW1lOiAoKSA9PiB7XG4gICAgICAgIHRoaXMuYXVkaW8udW5sb2NrKCk7XG4gICAgICAgIHRoaXMuYXVkaW8ucGxheSgndWlfY2xpY2snLCAwLjcpO1xuICAgICAgICB0aGlzLnN0YXJ0TmV3R2FtZSgpO1xuICAgICAgfSxcbiAgICAgIG9uQ29udGludWU6ICgpID0+IHtcbiAgICAgICAgdGhpcy5hdWRpby51bmxvY2soKTtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5KCd1aV9jbGljaycsIDAuNyk7XG4gICAgICAgIHRoaXMuY29udGludWVHYW1lKCk7XG4gICAgICB9LFxuICAgICAgb25SZXN1bWU6ICgpID0+IHtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5KCd1aV9jbGljaycsIDAuNyk7XG4gICAgICAgIHRoaXMucmVzdW1lR2FtZSgpO1xuICAgICAgfSxcbiAgICAgIG9uUmVzdGFydDogKCkgPT4ge1xuICAgICAgICB0aGlzLmF1ZGlvLnVubG9jaygpO1xuICAgICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3VpX2NsaWNrJywgMC43KTtcbiAgICAgICAgdGhpcy5zdGFydE5ld0dhbWUoKTtcbiAgICAgIH0sXG4gICAgICBvbk1haW5NZW51OiAoKSA9PiB7XG4gICAgICAgIHRoaXMuYXVkaW8ucGxheSgndWlfY2xpY2snLCAwLjcpO1xuICAgICAgICB0aGlzLnJldHVyblRvVGl0bGUoKTtcbiAgICAgIH0sXG4gICAgICBvblBhdXNlQ2xpY2s6ICgpID0+IHtcbiAgICAgICAgaWYgKHRoaXMuc2NyZWVuID09PSAncGxheWluZycpIHRoaXMucGF1c2VHYW1lKCk7XG4gICAgICAgIGVsc2UgaWYgKHRoaXMuc2NyZWVuID09PSAncGF1c2VkJykgdGhpcy5yZXN1bWVHYW1lKCk7XG4gICAgICB9LFxuICAgICAgb25NdXRlVG9nZ2xlOiAoKSA9PiB7XG4gICAgICAgIHRoaXMuYXVkaW8udW5sb2NrKCk7XG4gICAgICAgIHRoaXMuc2V0dGluZ3MubXV0ZWQgPSAhdGhpcy5zZXR0aW5ncy5tdXRlZDtcbiAgICAgICAgdGhpcy5hdWRpby5hcHBseVNldHRpbmdzKHRoaXMuc2V0dGluZ3MpO1xuICAgICAgICB0aGlzLnVpLnN5bmNTZXR0aW5nc0lucHV0cyh0aGlzLnNldHRpbmdzKTtcbiAgICAgICAgdm9pZCBzYXZlU2V0dGluZ3ModGhpcy5zZXR0aW5ncyk7XG4gICAgICB9LFxuICAgICAgb25TZXR0aW5nc0NoYW5nZTogKHMpID0+IHtcbiAgICAgICAgdGhpcy5zZXR0aW5ncyA9IHM7XG4gICAgICAgIHRoaXMuYXVkaW8uYXBwbHlTZXR0aW5ncyhzKTtcbiAgICAgICAgdGhpcy51aS5zeW5jU2V0dGluZ3NJbnB1dHMocyk7XG4gICAgICAgIHZvaWQgc2F2ZVNldHRpbmdzKHMpO1xuICAgICAgfSxcbiAgICB9KTtcblxuICAgIHRoaXMuYmluZElucHV0RXZlbnRzKCk7XG4gICAgdGhpcy5oYW5kbGVSZXNpemUoKTtcbiAgICB0aGlzLnJlZ2lzdGVyV2luZG93SGFuZGxlKCk7XG4gICAgdm9pZCB0aGlzLmluaXRBc3luYygpO1xuICB9XG5cbiAgcHJpdmF0ZSBhc3luYyBpbml0QXN5bmMoKTogUHJvbWlzZTx2b2lkPiB7XG4gICAgLy8gSHlkcmF0ZSBzZXR0aW5ncyAmIHNhdmUgYXN5bmNocm9ub3VzbHkgd2l0aG91dCBibG9ja2luZyBib290XG4gICAgY29uc3QgW2xvYWRlZFNldHRpbmdzLCBsb2FkZWRTYXZlXSA9IGF3YWl0IFByb21pc2UuYWxsKFtsb2FkU2V0dGluZ3MoKSwgbG9hZFNhdmUoKV0pO1xuICAgIHRoaXMuc2V0dGluZ3MgPSBsb2FkZWRTZXR0aW5ncztcbiAgICB0aGlzLmF1ZGlvLmFwcGx5U2V0dGluZ3ModGhpcy5zZXR0aW5ncyk7XG4gICAgdGhpcy51aS5zeW5jU2V0dGluZ3NJbnB1dHModGhpcy5zZXR0aW5ncyk7XG5cbiAgICBpZiAobG9hZGVkU2F2ZSAmJiBsb2FkZWRTYXZlLnN0YWdlID49IDEgJiYgbG9hZGVkU2F2ZS5zdGFnZSA8PSA0KSB7XG4gICAgICB0aGlzLmNhY2hlZFNhdmUgPSBsb2FkZWRTYXZlO1xuICAgICAgdGhpcy51aS5zZXRIYXNTYXZlKHRydWUpO1xuICAgIH1cblxuICAgIC8vIExvYWQgYWxsIC5nbGIgbW9kZWxzIGluIHBhcmFsbGVsXG4gICAgY29uc3QgbG9hZGVyID0gbmV3IEdMVEZMb2FkZXIoKTtcbiAgICBhd2FpdCBQcm9taXNlLmFsbChbXG4gICAgICB0aGlzLndvcmxkLmxvYWRFbnZpcm9ubWVudE1vZGVscyhsb2FkZXIpLFxuICAgICAgdGhpcy5ob3N0cy5mb3gubG9hZE1vZGVsKGxvYWRlciksXG4gICAgICB0aGlzLmhvc3RzLmh1bWFuLmxvYWRNb2RlbChsb2FkZXIpLFxuICAgICAgdGhpcy5ob3N0cy5zdG9uZWJhY2subG9hZE1vZGVsKGxvYWRlciksXG4gICAgXSk7XG4gICAgdGhpcy5hc3NldHNSZWFkeSA9IHRydWU7XG5cbiAgICB0aGlzLnVuc3Vic2NyaWJlQXV0b1NhdmUgPSByZWdpc3RlckF1dG9TYXZlKCgpID0+XG4gICAgICB0aGlzLnNjcmVlbiA9PT0gJ3BsYXlpbmcnID8gdGhpcy5idWlsZFNhdmVEYXRhKCkgOiBudWxsXG4gICAgKTtcbiAgfVxuXG4gIHB1YmxpYyBzdGFydExvb3AoKTogdm9pZCB7XG4gICAgY29uc3QgdGljayA9IChub3c6IG51bWJlcikgPT4ge1xuICAgICAgdGhpcy5yYWZJZCA9IHJlcXVlc3RBbmltYXRpb25GcmFtZSh0aWNrKTtcbiAgICAgIHRoaXMudGltZXIudXBkYXRlKG5vdyk7XG4gICAgICBjb25zdCBkdCA9IE1hdGgubWluKDAuMDUsIE1hdGgubWF4KDAuMDAxLCB0aGlzLnRpbWVyLmdldERlbHRhKCkpKTtcbiAgICAgIHRoaXMuc3RlcChkdCk7XG4gICAgICB0aGlzLnJlbmRlcmVyLnJlbmRlcih0aGlzLnNjZW5lLCB0aGlzLmNhbWVyYSk7XG4gICAgfTtcbiAgICB0aGlzLnJhZklkID0gcmVxdWVzdEFuaW1hdGlvbkZyYW1lKHRpY2spO1xuICB9XG5cbiAgcHVibGljIGhhbmRsZVJlc2l6ZSgpOiB2b2lkIHtcbiAgICBjb25zdCB3ID0gTWF0aC5tYXgoMSwgd2luZG93LmlubmVyV2lkdGgpO1xuICAgIGNvbnN0IGggPSBNYXRoLm1heCgxLCB3aW5kb3cuaW5uZXJIZWlnaHQpO1xuICAgIHRoaXMuY2FtZXJhLmFzcGVjdCA9IHcgLyBoO1xuICAgIHRoaXMuY2FtZXJhLnVwZGF0ZVByb2plY3Rpb25NYXRyaXgoKTtcbiAgICB0aGlzLnJlbmRlcmVyLnNldFNpemUodywgaCwgZmFsc2UpO1xuICB9XG5cbiAgcHJpdmF0ZSBiaW5kSW5wdXRFdmVudHMoKTogdm9pZCB7XG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ2tleWRvd24nLCAoZSkgPT4ge1xuICAgICAgY29uc3QgY29kZSA9IGUuY29kZTtcbiAgICAgIGlmIChjb2RlID09PSAnRXNjYXBlJykge1xuICAgICAgICBpZiAodGhpcy5zY3JlZW4gPT09ICdwbGF5aW5nJykge1xuICAgICAgICAgIHRoaXMucGF1c2VHYW1lKCk7XG4gICAgICAgIH0gZWxzZSBpZiAodGhpcy5zY3JlZW4gPT09ICdwYXVzZWQnKSB7XG4gICAgICAgICAgdGhpcy5yZXN1bWVHYW1lKCk7XG4gICAgICAgIH1cbiAgICAgICAgcmV0dXJuO1xuICAgICAgfVxuXG4gICAgICBpZiAodGhpcy5zY3JlZW4gIT09ICdwbGF5aW5nJykgcmV0dXJuO1xuICAgICAgdGhpcy5hdWRpby51bmxvY2soKTtcblxuICAgICAgaWYgKCF0aGlzLmtleXMuaGFzKGNvZGUpKSB7XG4gICAgICAgIGlmIChjb2RlID09PSAnS2V5RScpIHRoaXMudHJpZ2dlclBvc3Nlc3MoKTtcbiAgICAgICAgZWxzZSBpZiAoY29kZSA9PT0gJ0tleVEnKSB0aGlzLnRyaWdnZXJFeGl0KCk7XG4gICAgICAgIGVsc2UgaWYgKGNvZGUgPT09ICdLZXlGJykgdGhpcy50cmlnZ2VyQWJpbGl0eSgpO1xuICAgICAgICBlbHNlIGlmIChjb2RlID09PSAnU3BhY2UnKSB0aGlzLnRyaWdnZXJKdW1wKCk7XG4gICAgICB9XG4gICAgICB0aGlzLmtleXMuYWRkKGNvZGUpO1xuICAgIH0pO1xuXG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ2tleXVwJywgKGUpID0+IHtcbiAgICAgIHRoaXMua2V5cy5kZWxldGUoZS5jb2RlKTtcbiAgICB9KTtcblxuICAgIC8vIFBvaW50ZXIgbG9jayAmIG1vdXNlIGRyYWcgbG9va1xuICAgIHRoaXMuY2FudmFzLmFkZEV2ZW50TGlzdGVuZXIoJ21vdXNlZG93bicsIChlKSA9PiB7XG4gICAgICBpZiAodGhpcy5zY3JlZW4gIT09ICdwbGF5aW5nJykgcmV0dXJuO1xuICAgICAgdGhpcy5hdWRpby51bmxvY2soKTtcbiAgICAgIGlmIChlLmJ1dHRvbiA9PT0gMCAmJiAhdGhpcy5wb2ludGVyTG9ja2VkKSB7XG4gICAgICAgIHRoaXMubW91c2VEcmFnZ2luZyA9IHRydWU7XG4gICAgICAgIHRoaXMubGFzdE1vdXNlWCA9IGUuY2xpZW50WDtcbiAgICAgICAgdGhpcy5sYXN0TW91c2VZID0gZS5jbGllbnRZO1xuICAgICAgICBpZiAodHlwZW9mIHRoaXMuY2FudmFzLnJlcXVlc3RQb2ludGVyTG9jayA9PT0gJ2Z1bmN0aW9uJykge1xuICAgICAgICAgIHRyeSB7XG4gICAgICAgICAgICBjb25zdCBwID0gdGhpcy5jYW52YXMucmVxdWVzdFBvaW50ZXJMb2NrKCkgYXMgdW5rbm93biBhcyBQcm9taXNlPHZvaWQ+IHwgdW5kZWZpbmVkO1xuICAgICAgICAgICAgaWYgKHAgJiYgdHlwZW9mIHAuY2F0Y2ggPT09ICdmdW5jdGlvbicpIHAuY2F0Y2goKCkgPT4ge30pO1xuICAgICAgICAgIH0gY2F0Y2gge1xuICAgICAgICAgICAgLy8gSGVhZGxlc3MgLyBpZnJhbWUgbWF5IGRpc2FsbG93IHBvaW50ZXIgbG9jazsgZHJhZyBmYWxsYmFjayBzdGlsbCB3b3JrcyBzZWFtbGVzc2x5IVxuICAgICAgICAgIH1cbiAgICAgICAgfVxuICAgICAgfVxuICAgIH0pO1xuXG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ21vdXNldXAnLCAoKSA9PiB7XG4gICAgICB0aGlzLm1vdXNlRHJhZ2dpbmcgPSBmYWxzZTtcbiAgICB9KTtcblxuICAgIHdpbmRvdy5hZGRFdmVudExpc3RlbmVyKCdtb3VzZW1vdmUnLCAoZSkgPT4ge1xuICAgICAgaWYgKHRoaXMuc2NyZWVuICE9PSAncGxheWluZycpIHJldHVybjtcbiAgICAgIGlmICh0aGlzLnBvaW50ZXJMb2NrZWQpIHtcbiAgICAgICAgdGhpcy5hcHBseUxvb2tEZWx0YShlLm1vdmVtZW50WCwgZS5tb3ZlbWVudFkpO1xuICAgICAgfSBlbHNlIGlmICh0aGlzLm1vdXNlRHJhZ2dpbmcpIHtcbiAgICAgICAgY29uc3QgZHggPSBlLmNsaWVudFggLSB0aGlzLmxhc3RNb3VzZVg7XG4gICAgICAgIGNvbnN0IGR5ID0gZS5jbGllbnRZIC0gdGhpcy5sYXN0TW91c2VZO1xuICAgICAgICB0aGlzLmxhc3RNb3VzZVggPSBlLmNsaWVudFg7XG4gICAgICAgIHRoaXMubGFzdE1vdXNlWSA9IGUuY2xpZW50WTtcbiAgICAgICAgdGhpcy5hcHBseUxvb2tEZWx0YShkeCwgZHkpO1xuICAgICAgfVxuICAgIH0pO1xuXG4gICAgZG9jdW1lbnQuYWRkRXZlbnRMaXN0ZW5lcigncG9pbnRlcmxvY2tjaGFuZ2UnLCAoKSA9PiB7XG4gICAgICB0aGlzLnBvaW50ZXJMb2NrZWQgPSBkb2N1bWVudC5wb2ludGVyTG9ja0VsZW1lbnQgPT09IHRoaXMuY2FudmFzO1xuICAgIH0pO1xuXG4gICAgd2luZG93LmFkZEV2ZW50TGlzdGVuZXIoXG4gICAgICAnd2hlZWwnLFxuICAgICAgKGUpID0+IHtcbiAgICAgICAgaWYgKHRoaXMuc2NyZWVuICE9PSAncGxheWluZycpIHJldHVybjtcbiAgICAgICAgdGhpcy5jYW1ab29tRmFjdG9yID0gTWF0aC5tYXgoMC42NSwgTWF0aC5taW4oMS41NSwgdGhpcy5jYW1ab29tRmFjdG9yICsgZS5kZWx0YVkgKiAwLjAwMDgpKTtcbiAgICAgIH0sXG4gICAgICB7IHBhc3NpdmU6IHRydWUgfVxuICAgICk7XG5cbiAgICB3aW5kb3cuYWRkRXZlbnRMaXN0ZW5lcignYmx1cicsICgpID0+IHtcbiAgICAgIHRoaXMua2V5cy5jbGVhcigpO1xuICAgICAgdGhpcy5tb3VzZURyYWdnaW5nID0gZmFsc2U7XG4gICAgfSk7XG4gIH1cblxuICBwcml2YXRlIGFwcGx5TG9va0RlbHRhKGR4OiBudW1iZXIsIGR5OiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBzZW5zID0gMC4wMDI0ICogdGhpcy5zZXR0aW5ncy5zZW5zaXRpdml0eTtcbiAgICBjb25zdCBpbnZlcnQgPSB0aGlzLnNldHRpbmdzLmludmVydFkgPyAtMSA6IDE7XG4gICAgdGhpcy5jYW1ZYXcgLT0gZHggKiBzZW5zO1xuICAgIHRoaXMuY2FtUGl0Y2ggPSBNYXRoLm1heCgtMC40MiwgTWF0aC5taW4oMS4wNSwgdGhpcy5jYW1QaXRjaCArIGR5ICogc2VucyAqIGludmVydCkpO1xuICB9XG5cbiAgcHJpdmF0ZSBwb2xsSGFyZHdhcmVHYW1lcGFkKGR0OiBudW1iZXIpOiB7IG1vdmVYOiBudW1iZXI7IG1vdmVaOiBudW1iZXI7IHNwcmludDogYm9vbGVhbiB9IHtcbiAgICBsZXQgbW92ZVggPSAwO1xuICAgIGxldCBtb3ZlWiA9IDA7XG4gICAgbGV0IHNwcmludCA9IGZhbHNlO1xuICAgIGlmICghbmF2aWdhdG9yLmdldEdhbWVwYWRzKSByZXR1cm4geyBtb3ZlWCwgbW92ZVosIHNwcmludCB9O1xuICAgIGNvbnN0IHBhZHMgPSBuYXZpZ2F0b3IuZ2V0R2FtZXBhZHMoKTtcbiAgICBjb25zdCBncCA9IHBhZHMgJiYgcGFkc1swXTtcbiAgICBpZiAoIWdwKSByZXR1cm4geyBtb3ZlWCwgbW92ZVosIHNwcmludCB9O1xuXG4gICAgY29uc3QgZGVhZCA9ICh2OiBudW1iZXIpID0+IChNYXRoLmFicyh2KSA+IDAuMTYgPyB2IDogMCk7XG4gICAgbW92ZVggPSBkZWFkKGdwLmF4ZXNbMF0gfHwgMCk7XG4gICAgbW92ZVogPSBkZWFkKGdwLmF4ZXNbMV0gfHwgMCk7XG4gICAgY29uc3QgbG9va1ggPSBkZWFkKGdwLmF4ZXNbMl0gfHwgMCk7XG4gICAgY29uc3QgbG9va1kgPSBkZWFkKGdwLmF4ZXNbM10gfHwgMCk7XG4gICAgaWYgKGxvb2tYICE9PSAwIHx8IGxvb2tZICE9PSAwKSB7XG4gICAgICB0aGlzLmFwcGx5TG9va0RlbHRhKGxvb2tYICogZHQgKiA2MjAsIGxvb2tZICogZHQgKiA0MjApO1xuICAgIH1cblxuICAgIGNvbnN0IHByZXNzZWQgPSAoaWR4OiBudW1iZXIpID0+IEJvb2xlYW4oZ3AuYnV0dG9uc1tpZHhdPy5wcmVzc2VkKTtcbiAgICBjb25zdCBqdXN0UHJlc3NlZCA9IChpZHg6IG51bWJlcikgPT4gcHJlc3NlZChpZHgpICYmICF0aGlzLnByZXZHYW1lcGFkQnV0dG9uc1tpZHhdO1xuXG4gICAgc3ByaW50ID0gcHJlc3NlZCg0KSB8fCBwcmVzc2VkKDEwKTsgLy8gTEIgb3IgTDNcbiAgICBpZiAoanVzdFByZXNzZWQoMCkpIHRoaXMudHJpZ2dlckp1bXAoKTsgICAgICAgLy8gQVxuICAgIGlmIChqdXN0UHJlc3NlZCgxKSkgdGhpcy50cmlnZ2VyRXhpdCgpOyAgICAgICAvLyBCXG4gICAgaWYgKGp1c3RQcmVzc2VkKDIpKSB0aGlzLnRyaWdnZXJBYmlsaXR5KCk7ICAgIC8vIFhcbiAgICBpZiAoanVzdFByZXNzZWQoMykgfHwganVzdFByZXNzZWQoNSkpIHRoaXMudHJpZ2dlclBvc3Nlc3MoKTsgLy8gWSBvciBSQlxuICAgIGlmIChqdXN0UHJlc3NlZCg5KSkge1xuICAgICAgaWYgKHRoaXMuc2NyZWVuID09PSAncGxheWluZycpIHRoaXMucGF1c2VHYW1lKCk7XG4gICAgICBlbHNlIGlmICh0aGlzLnNjcmVlbiA9PT0gJ3BhdXNlZCcpIHRoaXMucmVzdW1lR2FtZSgpO1xuICAgIH1cblxuICAgIHRoaXMucHJldkdhbWVwYWRCdXR0b25zID0gZ3AuYnV0dG9ucy5tYXAoKGIpID0+IEJvb2xlYW4oYi5wcmVzc2VkKSk7XG4gICAgcmV0dXJuIHsgbW92ZVgsIG1vdmVaLCBzcHJpbnQgfTtcbiAgfVxuXG4gIHB1YmxpYyBzdGFydE5ld0dhbWUoKTogdm9pZCB7XG4gICAgdm9pZCBjbGVhclNhdmUoKTtcbiAgICB0aGlzLmNhY2hlZFNhdmUgPSBudWxsO1xuICAgIHRoaXMudWkuc2V0SGFzU2F2ZShmYWxzZSk7XG4gICAgdGhpcy5hcHBseVNhdmVTdGF0ZShjcmVhdGVEZWZhdWx0U2F2ZSgpKTtcbiAgICB0aGlzLmVudGVyR2FtZXBsYXkoKTtcbiAgICB0aGlzLnVpLnNob3dUb2FzdCgnVGhlIEVjaG8gYXdha2VucyBpbiBUaGUgRm9yZ290dGVuIFZhbGxleS4nLCAzLjQpO1xuICB9XG5cbiAgcHVibGljIGNvbnRpbnVlR2FtZSgpOiB2b2lkIHtcbiAgICBpZiAoIXRoaXMuY2FjaGVkU2F2ZSkge1xuICAgICAgdGhpcy5zdGFydE5ld0dhbWUoKTtcbiAgICAgIHJldHVybjtcbiAgICB9XG4gICAgdGhpcy5hcHBseVNhdmVTdGF0ZSh0aGlzLmNhY2hlZFNhdmUpO1xuICAgIHRoaXMuZW50ZXJHYW1lcGxheSgpO1xuICAgIHRoaXMudWkuc2hvd1RvYXN0KCdDb25zY2lvdXNuZXNzIHJlc3RvcmVkLicsIDIuNCk7XG4gIH1cblxuICBwcml2YXRlIGFwcGx5U2F2ZVN0YXRlKGRhdGE6IFNhdmVEYXRhKTogdm9pZCB7XG4gICAgdGhpcy5zdGFnZSA9IGRhdGEuc3RhZ2U7XG4gICAgdGhpcy5hY3RpdmVCb2R5ID0gZGF0YS5hY3RpdmVCb2R5O1xuICAgIHRoaXMuZm94UGFzc2VkVHVubmVsID0gZGF0YS5mb3hQYXNzZWRUdW5uZWw7XG4gICAgdGhpcy5lbGFwc2VkVGltZSA9IGRhdGEuZWxhcHNlZFRpbWU7XG4gICAgdGhpcy5wb3NzZXNzaW9uc0NvdW50ID0gZGF0YS5wb3NzZXNzaW9uc0NvdW50O1xuICAgIHRoaXMuc2NlbnRUaW1lciA9IDA7XG4gICAgdGhpcy5mb3hEYXNoVGltZXIgPSAwO1xuICAgIHRoaXMudHJhbnNpdGlvbi5hY3RpdmUgPSBmYWxzZTtcbiAgICB0aGlzLmtleXMuY2xlYXIoKTtcblxuICAgIHRoaXMud29ybGQucmVzZXRXb3JsZFN0YXRlKGRhdGEuZ2F0ZU9wZW4sIGRhdGEud2FsbFNoYXR0ZXJlZCk7XG5cbiAgICAvLyBSZXNldCBFY2hvICYgSG9zdCBwb3NpdGlvbnMgY2xlYW5seVxuICAgIHRoaXMuZWNob1Bvcy5zZXQoXG4gICAgICBkYXRhLnBvc2l0aW9ucy5lY2hvLngsXG4gICAgICB0aGlzLndvcmxkLmdldFRlcnJhaW5IZWlnaHQoZGF0YS5wb3NpdGlvbnMuZWNoby54LCBkYXRhLnBvc2l0aW9ucy5lY2hvLnopICsgMS40NSxcbiAgICAgIGRhdGEucG9zaXRpb25zLmVjaG8uelxuICAgICk7XG4gICAgdGhpcy5lY2hvVmVsLnNldCgwLCAwLCAwKTtcbiAgICB0aGlzLmVjaG9ZYXcgPSAwO1xuICAgIHRoaXMuZWNob1Zpc3VhbC5zbmFwVHJhaWwodGhpcy5lY2hvUG9zKTtcblxuICAgIGZvciAoY29uc3Qgc3BlY2llcyBvZiBbJ2ZveCcsICdodW1hbicsICdzdG9uZWJhY2snXSBhcyBjb25zdCkge1xuICAgICAgY29uc3QgaCA9IHRoaXMuaG9zdHNbc3BlY2llc107XG4gICAgICBjb25zdCBwID0gZGF0YS5wb3NpdGlvbnNbc3BlY2llc107XG4gICAgICBoLnBvc2l0aW9uLnNldChwLngsIHRoaXMud29ybGQuZ2V0VGVycmFpbkhlaWdodChwLngsIHAueiksIHAueik7XG4gICAgICBoLnZlbG9jaXR5LnNldCgwLCAwLCAwKTtcbiAgICAgIGgueWF3ID0gMDtcbiAgICAgIGguaXNQb3NzZXNzZWQgPSB0aGlzLmFjdGl2ZUJvZHkgPT09IHNwZWNpZXM7XG4gICAgICBoLnNldEhvbWUoaC5wb3NpdGlvbik7XG4gICAgICBoLnJvb3QucG9zaXRpb24uY29weShoLnBvc2l0aW9uKTtcbiAgICB9XG5cbiAgICB0aGlzLmVjaG9WaXN1YWwuc2V0VmlzaWJsZSh0aGlzLmFjdGl2ZUJvZHkgPT09ICdlY2hvJyk7XG4gICAgdGhpcy5jYW1ZYXcgPSAwO1xuICAgIHRoaXMuY2FtUGl0Y2ggPSAwLjI0O1xuICAgIHRoaXMuY2FtWm9vbUZhY3RvciA9IDEuMDtcblxuICAgIGNvbnN0IGNmZyA9IEJPRFlfQ09ORklHU1t0aGlzLmFjdGl2ZUJvZHldO1xuICAgIHRoaXMuY3VyQ2FtRGlzdCA9IGNmZy5jYW1lcmFEaXN0YW5jZTtcbiAgICB0aGlzLmN1ckNhbUhlaWdodCA9IGNmZy5jYW1lcmFIZWlnaHQ7XG4gICAgdGhpcy5jdXJDYW1Gb3YgPSBjZmcuY2FtZXJhRm92O1xuICAgIHRoaXMuY2FtRm9jdXNQb3MuY29weSh0aGlzLmdldEFjdGl2ZVBvc2l0aW9uKCkpO1xuXG4gICAgdGhpcy51aS51cGRhdGVCb2R5KHRoaXMuYWN0aXZlQm9keSk7XG4gICAgdGhpcy51aS51cGRhdGVTdGFnZSh0aGlzLnN0YWdlKTtcbiAgICB0aGlzLnVpLnVwZGF0ZUF1cmEodGhpcy5hY3RpdmVCb2R5LCBmYWxzZSk7XG4gIH1cblxuICBwcml2YXRlIGVudGVyR2FtZXBsYXkoKTogdm9pZCB7XG4gICAgdGhpcy5zY3JlZW4gPSAncGxheWluZyc7XG4gICAgdGhpcy51aS5zZXRTY3JlZW4oJ3BsYXlpbmcnKTtcbiAgICBzZXRUb3VjaEdhbWVwYWRDb250cm9scyh0cnVlLCAoZHgsIGR5KSA9PiB0aGlzLmFwcGx5TG9va0RlbHRhKGR4ICogMS40LCBkeSAqIDEuNCkpO1xuICAgIHRoaXMuc3luY1dpbmRvd1N0YXRlKCk7XG4gIH1cblxuICBwdWJsaWMgcGF1c2VHYW1lKCk6IHZvaWQge1xuICAgIGlmICh0aGlzLnNjcmVlbiAhPT0gJ3BsYXlpbmcnKSByZXR1cm47XG4gICAgdGhpcy5zY3JlZW4gPSAncGF1c2VkJztcbiAgICB0aGlzLmtleXMuY2xlYXIoKTtcbiAgICBpZiAoZG9jdW1lbnQucG9pbnRlckxvY2tFbGVtZW50ID09PSB0aGlzLmNhbnZhcykge1xuICAgICAgZG9jdW1lbnQuZXhpdFBvaW50ZXJMb2NrPy4oKTtcbiAgICB9XG4gICAgdGhpcy51aS5zZXRTY3JlZW4oJ3BhdXNlZCcpO1xuICAgIHNldFRvdWNoR2FtZXBhZENvbnRyb2xzKGZhbHNlKTtcbiAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICB9XG5cbiAgcHVibGljIHJlc3VtZUdhbWUoKTogdm9pZCB7XG4gICAgaWYgKHRoaXMuc2NyZWVuICE9PSAncGF1c2VkJykgcmV0dXJuO1xuICAgIHRoaXMuc2NyZWVuID0gJ3BsYXlpbmcnO1xuICAgIHRoaXMudWkuc2V0U2NyZWVuKCdwbGF5aW5nJyk7XG4gICAgc2V0VG91Y2hHYW1lcGFkQ29udHJvbHModHJ1ZSwgKGR4LCBkeSkgPT4gdGhpcy5hcHBseUxvb2tEZWx0YShkeCAqIDEuNCwgZHkgKiAxLjQpKTtcbiAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICB9XG5cbiAgcHVibGljIHJldHVyblRvVGl0bGUoKTogdm9pZCB7XG4gICAgdGhpcy5zY3JlZW4gPSAndGl0bGUnO1xuICAgIHRoaXMua2V5cy5jbGVhcigpO1xuICAgIGlmIChkb2N1bWVudC5wb2ludGVyTG9ja0VsZW1lbnQgPT09IHRoaXMuY2FudmFzKSB7XG4gICAgICBkb2N1bWVudC5leGl0UG9pbnRlckxvY2s/LigpO1xuICAgIH1cbiAgICB0aGlzLnVpLnNldFNjcmVlbigndGl0bGUnKTtcbiAgICB0aGlzLnVpLnVwZGF0ZUF1cmEoJ2h1bWFuJywgZmFsc2UpO1xuICAgIHNldFRvdWNoR2FtZXBhZENvbnRyb2xzKGZhbHNlKTtcbiAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICB9XG5cbiAgcHJpdmF0ZSBidWlsZFNhdmVEYXRhKCk6IFNhdmVEYXRhIHtcbiAgICByZXR1cm4ge1xuICAgICAgc2NoZW1hVmVyc2lvbjogMSxcbiAgICAgIHN0YWdlOiB0aGlzLnN0YWdlLFxuICAgICAgYWN0aXZlQm9keTogdGhpcy5hY3RpdmVCb2R5LFxuICAgICAgZ2F0ZU9wZW46IHRoaXMud29ybGQuZ2F0ZU9wZW4sXG4gICAgICB3YWxsU2hhdHRlcmVkOiB0aGlzLndvcmxkLndhbGxTaGF0dGVyZWQsXG4gICAgICBmb3hQYXNzZWRUdW5uZWw6IHRoaXMuZm94UGFzc2VkVHVubmVsLFxuICAgICAgZWxhcHNlZFRpbWU6IHRoaXMuZWxhcHNlZFRpbWUsXG4gICAgICBwb3NzZXNzaW9uc0NvdW50OiB0aGlzLnBvc3Nlc3Npb25zQ291bnQsXG4gICAgICBwb3NpdGlvbnM6IHtcbiAgICAgICAgZWNobzogeyB4OiB0aGlzLmVjaG9Qb3MueCwgeTogdGhpcy5lY2hvUG9zLnksIHo6IHRoaXMuZWNob1Bvcy56IH0sXG4gICAgICAgIGZveDogeyB4OiB0aGlzLmhvc3RzLmZveC5wb3NpdGlvbi54LCB5OiB0aGlzLmhvc3RzLmZveC5wb3NpdGlvbi55LCB6OiB0aGlzLmhvc3RzLmZveC5wb3NpdGlvbi56IH0sXG4gICAgICAgIGh1bWFuOiB7IHg6IHRoaXMuaG9zdHMuaHVtYW4ucG9zaXRpb24ueCwgeTogdGhpcy5ob3N0cy5odW1hbi5wb3NpdGlvbi55LCB6OiB0aGlzLmhvc3RzLmh1bWFuLnBvc2l0aW9uLnogfSxcbiAgICAgICAgc3RvbmViYWNrOiB7IHg6IHRoaXMuaG9zdHMuc3RvbmViYWNrLnBvc2l0aW9uLngsIHk6IHRoaXMuaG9zdHMuc3RvbmViYWNrLnBvc2l0aW9uLnksIHo6IHRoaXMuaG9zdHMuc3RvbmViYWNrLnBvc2l0aW9uLnogfSxcbiAgICAgIH0sXG4gICAgfTtcbiAgfVxuXG4gIHByaXZhdGUgc2F2ZUNoZWNrcG9pbnQoKTogdm9pZCB7XG4gICAgY29uc3Qgc25hcCA9IHRoaXMuYnVpbGRTYXZlRGF0YSgpO1xuICAgIHRoaXMuY2FjaGVkU2F2ZSA9IHNuYXA7XG4gICAgdGhpcy51aS5zZXRIYXNTYXZlKHRydWUpO1xuICAgIHZvaWQgd3JpdGVTYXZlKHNuYXApO1xuICB9XG5cbiAgcHJpdmF0ZSBnZXRBY3RpdmVQb3NpdGlvbigpOiBUSFJFRS5WZWN0b3IzIHtcbiAgICBpZiAodGhpcy5hY3RpdmVCb2R5ID09PSAnZWNobycpIHJldHVybiB0aGlzLmVjaG9Qb3M7XG4gICAgcmV0dXJuIHRoaXMuaG9zdHNbdGhpcy5hY3RpdmVCb2R5XS5wb3NpdGlvbjtcbiAgfVxuXG4gIHByaXZhdGUgZ2V0QWN0aXZlSG9zdCgpOiBIb3N0RW50aXR5IHwgbnVsbCB7XG4gICAgaWYgKHRoaXMuYWN0aXZlQm9keSA9PT0gJ2VjaG8nKSByZXR1cm4gbnVsbDtcbiAgICByZXR1cm4gdGhpcy5ob3N0c1t0aGlzLmFjdGl2ZUJvZHldO1xuICB9XG5cbiAgLy8gLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tXG4gIC8vIFBPU1NFU1NJT04gU1lTVEVNIChFID0gUG9zc2VzcywgUSA9IEV4aXQpXG4gIC8vIC0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLVxuICBwdWJsaWMgdHJpZ2dlclBvc3Nlc3MoKTogYm9vbGVhbiB7XG4gICAgaWYgKHRoaXMuc2NyZWVuICE9PSAncGxheWluZycgfHwgdGhpcy50cmFuc2l0aW9uLmFjdGl2ZSkgcmV0dXJuIGZhbHNlO1xuICAgIGlmICghdGhpcy50YXJnZXRlZEhvc3QpIHJldHVybiBmYWxzZTtcblxuICAgIGNvbnN0IHRhcmdldCA9IHRoaXMudGFyZ2V0ZWRIb3N0O1xuICAgIGNvbnN0IGZyb21Qb3MgPSB0aGlzLmdldEFjdGl2ZVBvc2l0aW9uKCkuY2xvbmUoKTtcbiAgICBjb25zdCBjdXJIb3N0ID0gdGhpcy5nZXRBY3RpdmVIb3N0KCk7XG5cbiAgICBpZiAoY3VySG9zdCkge1xuICAgICAgLy8gUmVsZWFzZSBvbGQgaG9zdCBiYWNrIHRvIGF1dG9ub21vdXMgd29ybGQgQUkgY2xlYW5seVxuICAgICAgZnJvbVBvcy55ICs9IGN1ckhvc3QuY29uZmlnLmhlaWdodCAqIDAuNztcbiAgICAgIGN1ckhvc3QuaXNQb3NzZXNzZWQgPSBmYWxzZTtcbiAgICAgIGN1ckhvc3Quc2V0SG9tZShjdXJIb3N0LnBvc2l0aW9uKTtcbiAgICAgIGN1ckhvc3QudHJpZ2dlckV5ZUdsb3coMC44KTtcbiAgICB9XG5cbiAgICAvLyBMYXVuY2ggRWNobyB0cmFuc2ZlciBwYXJ0aWNsZSBhcmMgdG93YXJkIHRhcmdldFxuICAgIHRoaXMuZWNob1Zpc3VhbC5zZXRWaXNpYmxlKHRydWUpO1xuICAgIHRoaXMuZWNob1Zpc3VhbC5zbmFwVHJhaWwoZnJvbVBvcyk7XG4gICAgdGhpcy50cmFuc2l0aW9uID0ge1xuICAgICAgYWN0aXZlOiB0cnVlLFxuICAgICAgZnJvbVBvcyxcbiAgICAgIHRvSG9zdDogdGFyZ2V0LFxuICAgICAgdGFyZ2V0UG9zOiB0YXJnZXQucG9zaXRpb24uY2xvbmUoKS5hZGQobmV3IFRIUkVFLlZlY3RvcjMoMCwgdGFyZ2V0LmNvbmZpZy5oZWlnaHQgKiAwLjY1LCAwKSksXG4gICAgICBwcm9ncmVzczogMCxcbiAgICAgIGR1cmF0aW9uOiAwLjU4LFxuICAgIH07XG5cbiAgICB0aGlzLmF1ZGlvLnBsYXkoJ3Bvc3Nlc3MnLCAwLjkpO1xuICAgIHRoaXMucG9zc2Vzc2lvbnNDb3VudCsrO1xuICAgIHJldHVybiB0cnVlO1xuICB9XG5cbiAgcHVibGljIHRyaWdnZXJFeGl0KCk6IGJvb2xlYW4ge1xuICAgIGlmICh0aGlzLnNjcmVlbiAhPT0gJ3BsYXlpbmcnIHx8IHRoaXMudHJhbnNpdGlvbi5hY3RpdmUpIHJldHVybiBmYWxzZTtcbiAgICBjb25zdCBjdXJIb3N0ID0gdGhpcy5nZXRBY3RpdmVIb3N0KCk7XG4gICAgaWYgKCFjdXJIb3N0KSByZXR1cm4gZmFsc2U7XG5cbiAgICBjb25zdCBmcm9tUG9zID0gY3VySG9zdC5wb3NpdGlvbi5jbG9uZSgpLmFkZChuZXcgVEhSRUUuVmVjdG9yMygwLCBjdXJIb3N0LmNvbmZpZy5oZWlnaHQgKiAwLjc1LCAwKSk7XG4gICAgLy8gUGxhY2UgRWNobyBzYWZlbHkgYmVoaW5kL2Fib3ZlIHRoZSBob3N0XG4gICAgY29uc3QgZXhpdE9mZnNldCA9IG5ldyBUSFJFRS5WZWN0b3IzKE1hdGguc2luKHRoaXMuY2FtWWF3KSAqIDEuOSwgMS41LCBNYXRoLmNvcyh0aGlzLmNhbVlhdykgKiAxLjkpO1xuICAgIGNvbnN0IGRlc3QgPSBjdXJIb3N0LnBvc2l0aW9uLmNsb25lKCkuYWRkKGV4aXRPZmZzZXQpO1xuICAgIHRoaXMud29ybGQucmVzb2x2ZUNvbGxpc2lvbihkZXN0LCBCT0RZX0NPTkZJR1MuZWNoby5yYWRpdXMsIEJPRFlfQ09ORklHUy5lY2hvLmhlaWdodCwgdHJ1ZSwgdHJ1ZSk7XG4gICAgZGVzdC55ID0gdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KGRlc3QueCwgZGVzdC56KSArIDEuNDU7XG5cbiAgICBjdXJIb3N0LmlzUG9zc2Vzc2VkID0gZmFsc2U7XG4gICAgY3VySG9zdC52ZWxvY2l0eS5zZXQoMCwgMCwgMCk7XG4gICAgY3VySG9zdC5zZXRIb21lKGN1ckhvc3QucG9zaXRpb24pO1xuICAgIGN1ckhvc3QudHJpZ2dlckV5ZUdsb3coMC45KTtcblxuICAgIHRoaXMuZWNob1Zpc3VhbC5zZXRWaXNpYmxlKHRydWUpO1xuICAgIHRoaXMuZWNob1Zpc3VhbC5zbmFwVHJhaWwoZnJvbVBvcyk7XG4gICAgdGhpcy50cmFuc2l0aW9uID0ge1xuICAgICAgYWN0aXZlOiB0cnVlLFxuICAgICAgZnJvbVBvcyxcbiAgICAgIHRvSG9zdDogbnVsbCxcbiAgICAgIHRhcmdldFBvczogZGVzdCxcbiAgICAgIHByb2dyZXNzOiAwLFxuICAgICAgZHVyYXRpb246IDAuNDIsXG4gICAgfTtcblxuICAgIHRoaXMuc2NlbnRUaW1lciA9IDA7XG4gICAgdGhpcy5hdWRpby5wbGF5KCdleGl0JywgMC44NSk7XG4gICAgcmV0dXJuIHRydWU7XG4gIH1cblxuICBwcml2YXRlIGNvbXBsZXRlVHJhbnNpdGlvbigpOiB2b2lkIHtcbiAgICBjb25zdCB0ID0gdGhpcy50cmFuc2l0aW9uO1xuICAgIHQuYWN0aXZlID0gZmFsc2U7XG5cbiAgICBpZiAodC50b0hvc3QpIHtcbiAgICAgIHRoaXMuYWN0aXZlQm9keSA9IHQudG9Ib3N0LnNwZWNpZXM7XG4gICAgICB0LnRvSG9zdC5pc1Bvc3Nlc3NlZCA9IHRydWU7XG4gICAgICB0LnRvSG9zdC50cmlnZ2VyRXllR2xvdygyLjQpO1xuICAgICAgdGhpcy5lY2hvVmlzdWFsLnNldFZpc2libGUoZmFsc2UpO1xuICAgICAgdGhpcy51aS5zaG93VG9hc3QoYFBvc3Nlc3NlZCAke3QudG9Ib3N0LmNvbmZpZy5uYW1lfWAsIDIuMik7XG5cbiAgICAgIC8vIFVwZGF0ZSBtaXNzaW9uIGd1aWRhbmNlIGlmIGRpc2NvdmVyaW5nIG5ldyB2ZXNzZWxcbiAgICAgIGlmICh0LnRvSG9zdC5zcGVjaWVzID09PSAnZm94JyAmJiB0aGlzLnN0YWdlID09PSAxKSB7XG4gICAgICAgIHRoaXMudWkuc2hvd1RvYXN0KCdQcmVzcyBbRl0gZm9yIFNjZW50IFZpc2lvbiAmIERhc2ggdG8gZmluZCB0aGUgcm9ja3kgYnVycm93IScsIDMuNik7XG4gICAgICB9IGVsc2UgaWYgKHQudG9Ib3N0LnNwZWNpZXMgPT09ICdodW1hbicgJiYgdGhpcy5zdGFnZSA8PSAyKSB7XG4gICAgICAgIHRoaXMuc3RhZ2UgPSAyO1xuICAgICAgICB0aGlzLnVpLnVwZGF0ZVN0YWdlKDIpO1xuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnQXBwcm9hY2ggdGhlIGdsb3dpbmcgQW5jaWVudCBSdW5lIFBlZGVzdGFsIGFuZCBwcmVzcyBbRl0uJywgMy40KTtcbiAgICAgIH0gZWxzZSBpZiAodC50b0hvc3Quc3BlY2llcyA9PT0gJ3N0b25lYmFjaycgJiYgdGhpcy5zdGFnZSA8PSAzKSB7XG4gICAgICAgIHRoaXMuc3RhZ2UgPSAzO1xuICAgICAgICB0aGlzLnVpLnVwZGF0ZVN0YWdlKDMpO1xuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnRmFjZSB0aGUgQ3JhY2tlZCBTdG9uZSBXYWxsIGFuZCBwcmVzcyBbRl0gdG8gc2hhdHRlciBpdCEnLCAzLjQpO1xuICAgICAgfVxuICAgIH0gZWxzZSB7XG4gICAgICB0aGlzLmFjdGl2ZUJvZHkgPSAnZWNobyc7XG4gICAgICB0aGlzLmVjaG9Qb3MuY29weSh0LnRhcmdldFBvcyk7XG4gICAgICB0aGlzLmVjaG9WZWwuc2V0KDAsIDAsIDApO1xuICAgICAgdGhpcy5lY2hvVmlzdWFsLnNldFZpc2libGUodHJ1ZSk7XG4gICAgfVxuXG4gICAgdGhpcy51aS51cGRhdGVCb2R5KHRoaXMuYWN0aXZlQm9keSk7XG4gICAgdGhpcy51aS51cGRhdGVBdXJhKHRoaXMuYWN0aXZlQm9keSwgdGhpcy5zY2VudFRpbWVyID4gMCk7XG4gICAgdGhpcy5zYXZlQ2hlY2twb2ludCgpO1xuICB9XG5cbiAgLy8gLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tXG4gIC8vIFVOSVFVRSBCT0RZIEFCSUxJVElFUyAoRikgJiBKVU1QIChTcGFjZSlcbiAgLy8gLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tXG4gIHByaXZhdGUgdHJpZ2dlckp1bXAoKTogdm9pZCB7XG4gICAgaWYgKHRoaXMudHJhbnNpdGlvbi5hY3RpdmUpIHJldHVybjtcbiAgICBjb25zdCBjZmcgPSBCT0RZX0NPTkZJR1NbdGhpcy5hY3RpdmVCb2R5XTtcbiAgICBpZiAodGhpcy5hY3RpdmVCb2R5ID09PSAnZWNobycpIHtcbiAgICAgIHRoaXMuZWNob1ZlbC55ID0gY2ZnLmp1bXBWZWxvY2l0eTtcbiAgICAgIHJldHVybjtcbiAgICB9XG4gICAgY29uc3QgaG9zdCA9IHRoaXMuZ2V0QWN0aXZlSG9zdCgpO1xuICAgIGlmIChob3N0ICYmIGhvc3QuZ3JvdW5kZWQpIHtcbiAgICAgIGhvc3QudmVsb2NpdHkueSA9IGNmZy5qdW1wVmVsb2NpdHk7XG4gICAgICBob3N0Lmdyb3VuZGVkID0gZmFsc2U7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHRyaWdnZXJBYmlsaXR5KCk6IGJvb2xlYW4ge1xuICAgIGlmICh0aGlzLnNjcmVlbiAhPT0gJ3BsYXlpbmcnIHx8IHRoaXMudHJhbnNpdGlvbi5hY3RpdmUpIHJldHVybiBmYWxzZTtcbiAgICBjb25zdCBib2R5ID0gdGhpcy5hY3RpdmVCb2R5O1xuICAgIGNvbnN0IGNmZyA9IEJPRFlfQ09ORklHU1tib2R5XTtcbiAgICBpZiAodGhpcy5hYmlsaXR5Q29vbGRvd25zW2JvZHldID4gMCkgcmV0dXJuIGZhbHNlO1xuXG4gICAgY29uc3QgcG9zID0gdGhpcy5nZXRBY3RpdmVQb3NpdGlvbigpO1xuXG4gICAgLy8gQ2hlY2sgU3RhZ2UgNCBTYW5jdHVhcnkgQXdha2VuaW5nIGZpcnN0IChhbnkgYm9keSBjYW4gYXdha2VuIGl0IG9uY2Ugd2FsbCBpcyBzaGF0dGVyZWQhKVxuICAgIGNvbnN0IGRpc3RTYW5jdHVhcnkgPSBNYXRoLmh5cG90KFxuICAgICAgcG9zLnggLSB0aGlzLndvcmxkLnNhbmN0dWFyeVBvcy54LFxuICAgICAgcG9zLnogLSB0aGlzLndvcmxkLnNhbmN0dWFyeVBvcy56XG4gICAgKTtcbiAgICBpZiAoZGlzdFNhbmN0dWFyeSA8IDYuMiAmJiB0aGlzLndvcmxkLndhbGxTaGF0dGVyZWQpIHtcbiAgICAgIHRoaXMuc3RhcnRBd2FrZW5pbmdDaW5lbWF0aWMoKTtcbiAgICAgIHJldHVybiB0cnVlO1xuICAgIH1cblxuICAgIHRoaXMuYWJpbGl0eUNvb2xkb3duc1tib2R5XSA9IGNmZy5hYmlsaXR5Q29vbGRvd247XG5cbiAgICBpZiAoYm9keSA9PT0gJ2VjaG8nKSB7XG4gICAgICB0aGlzLmF1ZGlvLnBsYXkoJ3Bvc3Nlc3MnLCAwLjQ1LCAxLjM1KTtcbiAgICAgIHRoaXMud29ybGQudHJpZ2dlclNob2Nrd2F2ZShwb3MpO1xuICAgICAgdGhpcy51aS5zaG93VG9hc3QoJ1NwaXJpdCBQdWxzZSBcdTIwMTQgRm9sbG93IHRoZSBnb2xkZW4gY29tcGFzcyBkaWFtb25kIHRvIGEgbGl2aW5nIHZlc3NlbC4nLCAyLjgpO1xuICAgICAgcmV0dXJuIHRydWU7XG4gICAgfVxuXG4gICAgaWYgKGJvZHkgPT09ICdmb3gnKSB7XG4gICAgICBjb25zdCBmb3ggPSB0aGlzLmhvc3RzLmZveDtcbiAgICAgIGZveC50cmlnZ2VyQWJpbGl0eUFuaW0oMC42KTtcbiAgICAgIHRoaXMuc2NlbnRUaW1lciA9IDkuMDtcbiAgICAgIHRoaXMuZm94RGFzaFRpbWVyID0gMC4yODtcbiAgICAgIHRoaXMuZm94RGFzaERpci5zZXQoLU1hdGguc2luKGZveC55YXcpLCAwLCAtTWF0aC5jb3MoZm94LnlhdykpLm5vcm1hbGl6ZSgpO1xuICAgICAgdGhpcy5hdWRpby5wbGF5KCdmb3hfYWJpbGl0eScsIDAuODUpO1xuICAgICAgdGhpcy51aS51cGRhdGVBdXJhKCdmb3gnLCB0cnVlKTtcblxuICAgICAgLy8gSGVscGZ1bCBoaW50IGlmIG5lYXIgSHVtYW4gUnVuZSBQZWRlc3RhbCBhcyBGb3hcbiAgICAgIGNvbnN0IGRpc3RQZWQgPSBNYXRoLmh5cG90KFxuICAgICAgICBmb3gucG9zaXRpb24ueCAtIHRoaXMud29ybGQucnVuZVBlZGVzdGFsUG9zLngsXG4gICAgICAgIGZveC5wb3NpdGlvbi56IC0gdGhpcy53b3JsZC5ydW5lUGVkZXN0YWxQb3MuelxuICAgICAgKTtcbiAgICAgIGlmIChkaXN0UGVkIDwgNC41ICYmICF0aGlzLndvcmxkLmdhdGVPcGVuKSB7XG4gICAgICAgIHRoaXMudWkuc2hvd1RvYXN0KCdPbmx5IGh1bWFuIGhhbmRzIGNhbiBhY3RpdmF0ZSB0aGlzIGFuY2llbnQgbWVjaGFuaXNtISBQcmVzcyBbRV0gb24gdGhlIFNjb3V0LicsIDMuNCk7XG4gICAgICB9IGVsc2Uge1xuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnU2NlbnQtVHJhY2tpbmcgVmlzaW9uIGFjdGl2ZSBcdTIwMTQgRm9sbG93IHRoZSBnbG93aW5nIHRyYWlsIScsIDIuOCk7XG4gICAgICB9XG4gICAgICByZXR1cm4gdHJ1ZTtcbiAgICB9XG5cbiAgICBpZiAoYm9keSA9PT0gJ2h1bWFuJykge1xuICAgICAgY29uc3QgaHVtYW4gPSB0aGlzLmhvc3RzLmh1bWFuO1xuICAgICAgaHVtYW4udHJpZ2dlckFiaWxpdHlBbmltKDAuNzUpO1xuICAgICAgY29uc3QgZGlzdFBlZCA9IE1hdGguaHlwb3QoXG4gICAgICAgIGh1bWFuLnBvc2l0aW9uLnggLSB0aGlzLndvcmxkLnJ1bmVQZWRlc3RhbFBvcy54LFxuICAgICAgICBodW1hbi5wb3NpdGlvbi56IC0gdGhpcy53b3JsZC5ydW5lUGVkZXN0YWxQb3MuelxuICAgICAgKTtcbiAgICAgIGlmIChkaXN0UGVkIDwgNS4wICYmICF0aGlzLndvcmxkLmdhdGVPcGVuKSB7XG4gICAgICAgIHRoaXMud29ybGQub3BlbkdhdGUoKTtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5KCdydW5lX2dhdGUnLCAwLjk1KTtcbiAgICAgICAgdGhpcy5jYW1TaGFrZSA9IDAuMzU7XG4gICAgICAgIHRoaXMuc3RhZ2UgPSAzO1xuICAgICAgICB0aGlzLnVpLnVwZGF0ZVN0YWdlKDMpO1xuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnQW5jaWVudCBNZWNoYW5pc20gQWN0aXZhdGVkIFx1MjAxNCBUaGUgU2VhbGVkIFN0b25lIEdhdGUgcmlzZXMhJywgMy42KTtcbiAgICAgICAgdGhpcy5zYXZlQ2hlY2twb2ludCgpO1xuICAgICAgfSBlbHNlIHtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5KCdwb3NzZXNzJywgMC40LCAxLjIpO1xuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnTW92ZSBjbG9zZXIgdG8gYW4gYW5jaWVudCBydW5lIHBlZGVzdGFsIG9yIG1lY2hhbmlzbSB0byBhY3RpdmF0ZSBpdC4nLCAyLjUpO1xuICAgICAgfVxuICAgICAgcmV0dXJuIHRydWU7XG4gICAgfVxuXG4gICAgaWYgKGJvZHkgPT09ICdzdG9uZWJhY2snKSB7XG4gICAgICBjb25zdCBzYiA9IHRoaXMuaG9zdHMuc3RvbmViYWNrO1xuICAgICAgc2IudHJpZ2dlckFiaWxpdHlBbmltKDAuODUpO1xuICAgICAgdGhpcy5hdWRpby5wbGF5KCdzbWFzaCcsIDAuOTUpO1xuICAgICAgdGhpcy53b3JsZC50cmlnZ2VyU2hvY2t3YXZlKHNiLnBvc2l0aW9uKTtcbiAgICAgIHRoaXMuY2FtU2hha2UgPSAwLjY1O1xuXG4gICAgICBjb25zdCBkaXN0V2FsbCA9IE1hdGguaHlwb3QoXG4gICAgICAgIHNiLnBvc2l0aW9uLnggLSB0aGlzLndvcmxkLmNyYWNrZWRXYWxsUG9zLngsXG4gICAgICAgIHNiLnBvc2l0aW9uLnogLSB0aGlzLndvcmxkLmNyYWNrZWRXYWxsUG9zLnpcbiAgICAgICk7XG4gICAgICBpZiAoZGlzdFdhbGwgPCA3LjIgJiYgIXRoaXMud29ybGQud2FsbFNoYXR0ZXJlZCkge1xuICAgICAgICB0aGlzLndvcmxkLnNoYXR0ZXJDcmFja2VkV2FsbCgpO1xuICAgICAgICB0aGlzLnN0YWdlID0gNDtcbiAgICAgICAgdGhpcy51aS51cGRhdGVTdGFnZSg0KTtcbiAgICAgICAgdGhpcy51aS5zaG93VG9hc3QoJ1RoZSBDcmFja2VkIFN0b25lIFdhbGwgc2hhdHRlcnMhIFRoZSBTYW5jdHVhcnkgb2YgRWNob2VzIGxpZXMgYWhlYWQuJywgMy44KTtcbiAgICAgICAgdGhpcy5zYXZlQ2hlY2twb2ludCgpO1xuICAgICAgfSBlbHNlIHtcbiAgICAgICAgLy8gQWxzbyBzaG92ZSBuZWFyYnkgYm91bGRlciBmb3JjZWZ1bGx5IGlmIGluIHJhbmdlXG4gICAgICAgIGNvbnN0IGRiID0gTWF0aC5oeXBvdChcbiAgICAgICAgICBzYi5wb3NpdGlvbi54IC0gdGhpcy53b3JsZC5ib3VsZGVyUG9zLngsXG4gICAgICAgICAgc2IucG9zaXRpb24ueiAtIHRoaXMud29ybGQuYm91bGRlclBvcy56XG4gICAgICAgICk7XG4gICAgICAgIGlmIChkYiA8IDQuNSkge1xuICAgICAgICAgIGNvbnN0IHB1c2hYID0gdGhpcy53b3JsZC5ib3VsZGVyUG9zLnggLSBzYi5wb3NpdGlvbi54O1xuICAgICAgICAgIGNvbnN0IHB1c2haID0gdGhpcy53b3JsZC5ib3VsZGVyUG9zLnogLSBzYi5wb3NpdGlvbi56O1xuICAgICAgICAgIGNvbnN0IGxlbiA9IE1hdGgubWF4KDAuMDEsIE1hdGguaHlwb3QocHVzaFgsIHB1c2haKSk7XG4gICAgICAgICAgdGhpcy53b3JsZC5ib3VsZGVyUG9zLnggKz0gKHB1c2hYIC8gbGVuKSAqIDIuMjtcbiAgICAgICAgICB0aGlzLndvcmxkLmJvdWxkZXJQb3MueiArPSAocHVzaFogLyBsZW4pICogMi4yO1xuICAgICAgICAgIHRoaXMud29ybGQuYm91bGRlclBvcy55ID1cbiAgICAgICAgICAgIHRoaXMud29ybGQuZ2V0VGVycmFpbkhlaWdodCh0aGlzLndvcmxkLmJvdWxkZXJQb3MueCwgdGhpcy53b3JsZC5ib3VsZGVyUG9zLnopICsgMS4wNTtcbiAgICAgICAgICB0aGlzLndvcmxkLmJvdWxkZXJNZXNoLnBvc2l0aW9uLmNvcHkodGhpcy53b3JsZC5ib3VsZGVyUG9zKTtcbiAgICAgICAgfVxuICAgICAgICB0aGlzLnVpLnNob3dUb2FzdCgnU2Vpc21pYyBTbWFzaCEnLCAxLjUpO1xuICAgICAgfVxuICAgICAgcmV0dXJuIHRydWU7XG4gICAgfVxuXG4gICAgcmV0dXJuIGZhbHNlO1xuICB9XG5cbiAgcHJpdmF0ZSBzdGFydEF3YWtlbmluZ0NpbmVtYXRpYygpOiB2b2lkIHtcbiAgICB0aGlzLnNjcmVlbiA9ICdjaW5lbWF0aWMnO1xuICAgIHRoaXMuc3RhZ2UgPSA1O1xuICAgIHRoaXMuY2luZW1hdGljVGltZXIgPSAwO1xuICAgIHRoaXMua2V5cy5jbGVhcigpO1xuICAgIGlmIChkb2N1bWVudC5wb2ludGVyTG9ja0VsZW1lbnQgPT09IHRoaXMuY2FudmFzKSB7XG4gICAgICBkb2N1bWVudC5leGl0UG9pbnRlckxvY2s/LigpO1xuICAgIH1cbiAgICB0aGlzLnVpLnNldFNjcmVlbignY2luZW1hdGljJyk7XG4gICAgc2V0VG91Y2hHYW1lcGFkQ29udHJvbHMoZmFsc2UpO1xuICAgIHRoaXMuYXVkaW8ucGxheSgnYXdha2VuaW5nJywgMS4wKTtcbiAgICB2b2lkIGNsZWFyU2F2ZSgpO1xuICAgIHRoaXMuY2FjaGVkU2F2ZSA9IG51bGw7XG4gICAgdGhpcy51aS5zZXRIYXNTYXZlKGZhbHNlKTtcbiAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICB9XG5cbiAgLy8gLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tXG4gIC8vIFNJTVVMQVRJT04gU1RFUFxuICAvLyAtLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS1cbiAgcHVibGljIHN0ZXAoZHQ6IG51bWJlcik6IHZvaWQge1xuICAgIC8vIDEuIEFsd2F5cyBhbmltYXRlIGxpdmUgM0QgdmFsbGV5IGVudmlyb25tZW50XG4gICAgdGhpcy53b3JsZC51cGRhdGUoZHQsIHRoaXMuc2NlbnRUaW1lciA+IDApO1xuXG4gICAgLy8gMi4gVGl0bGUgc2NyZWVuIGxpdmUgM0QgY2FtZXJhIG9yYml0IGFyb3VuZCBUaGUgRWNobyBpbiB0aGUgc3VubGl0IGZvcmVzdFxuICAgIGlmICh0aGlzLnNjcmVlbiA9PT0gJ3RpdGxlJykge1xuICAgICAgdGhpcy5tZW51T3JiaXRBbmdsZSArPSBkdCAqIDAuMjI7XG4gICAgICB0aGlzLmVjaG9WaXN1YWwuc2V0VmlzaWJsZSh0cnVlKTtcbiAgICAgIHRoaXMuZWNob1Zpc3VhbC51cGRhdGUoZHQsIHRoaXMuZWNob1BvcywgMS4xKTtcbiAgICAgIGZvciAoY29uc3QgaCBvZiB0aGlzLmhvc3RMaXN0KSB7XG4gICAgICAgIGgudXBkYXRlQXV0b25vbW91c0FJKFxuICAgICAgICAgIGR0LFxuICAgICAgICAgICh4LCB6KSA9PiB0aGlzLndvcmxkLmdldFRlcnJhaW5IZWlnaHQoeCwgeiksXG4gICAgICAgICAgKHAsIHIsIGh0LCBjZiwgaWUpID0+IHRoaXMud29ybGQucmVzb2x2ZUNvbGxpc2lvbihwLCByLCBodCwgY2YsIGllKVxuICAgICAgICApO1xuICAgICAgICBoLnVwZGF0ZUFuaW1hdGlvbihkdCwgTWF0aC5oeXBvdChoLnZlbG9jaXR5LngsIGgudmVsb2NpdHkueiksIGZhbHNlKTtcbiAgICAgIH1cbiAgICAgIGNvbnN0IHIgPSA4LjQ7XG4gICAgICBjb25zdCBvcmJpdEEgPSBNYXRoLnNpbih0aGlzLm1lbnVPcmJpdEFuZ2xlKSAqIDAuNDI7XG4gICAgICB0aGlzLmNhbWVyYS5wb3NpdGlvbi5zZXQoXG4gICAgICAgIHRoaXMuZWNob1Bvcy54ICsgTWF0aC5zaW4ob3JiaXRBKSAqIHIsXG4gICAgICAgIHRoaXMuZWNob1Bvcy55ICsgMS44NSxcbiAgICAgICAgdGhpcy5lY2hvUG9zLnogKyBNYXRoLmNvcyhvcmJpdEEpICogclxuICAgICAgKTtcbiAgICAgIHRoaXMuY2FtZXJhLmxvb2tBdCh0aGlzLmVjaG9Qb3MueCArIDAuNiwgdGhpcy5lY2hvUG9zLnkgKyAwLjQ1LCB0aGlzLmVjaG9Qb3MueiAtIDguNSk7XG4gICAgICB0aGlzLnVwZGF0ZVN1blNoYWRvd0ZvY3VzKHRoaXMuZWNob1Bvcyk7XG4gICAgICByZXR1cm47XG4gICAgfVxuXG4gICAgLy8gMy4gU3RhZ2UgNCBTdXBlcm5hdHVyYWwgQXdha2VuaW5nIENpbmVtYXRpY1xuICAgIGlmICh0aGlzLnNjcmVlbiA9PT0gJ2NpbmVtYXRpYycpIHtcbiAgICAgIHRoaXMuY2luZW1hdGljVGltZXIgKz0gZHQ7XG4gICAgICB0aGlzLndvcmxkLmF3YWtlbmluZ1Byb2dyZXNzID0gTWF0aC5taW4oMSwgdGhpcy5jaW5lbWF0aWNUaW1lciAvIDMuNCk7XG4gICAgICBjb25zdCBzcCA9IHRoaXMud29ybGQuc2FuY3R1YXJ5UG9zO1xuICAgICAgY29uc3QgYW5nID0gdGhpcy5jaW5lbWF0aWNUaW1lciAqIDAuNjU7XG4gICAgICBjb25zdCBkaXN0ID0gMTIgKyB0aGlzLmNpbmVtYXRpY1RpbWVyICogMS40O1xuICAgICAgY29uc3QgaGVpZ2h0ID0gNC4yICsgdGhpcy5jaW5lbWF0aWNUaW1lciAqIDIuMTtcbiAgICAgIHRoaXMuY2FtZXJhLnBvc2l0aW9uLnNldChzcC54ICsgTWF0aC5zaW4oYW5nKSAqIGRpc3QsIHNwLnkgKyBoZWlnaHQsIHNwLnogKyBNYXRoLmNvcyhhbmcpICogZGlzdCk7XG4gICAgICB0aGlzLmNhbWVyYS5sb29rQXQoc3AueCwgc3AueSArIDMuNiwgc3Aueik7XG4gICAgICB0aGlzLmVjaG9WaXN1YWwuc2V0VmlzaWJsZSh0cnVlKTtcbiAgICAgIHRoaXMuZWNob1Zpc3VhbC51cGRhdGUoXG4gICAgICAgIGR0LFxuICAgICAgICBuZXcgVEhSRUUuVmVjdG9yMyhzcC54LCBzcC55ICsgMy4yICsgdGhpcy53b3JsZC5hd2FrZW5pbmdQcm9ncmVzcyAqIDIuNCwgc3AueiksXG4gICAgICAgIDEuNlxuICAgICAgKTtcbiAgICAgIGlmICh0aGlzLmNpbmVtYXRpY1RpbWVyID49IDMuOCkge1xuICAgICAgICB0aGlzLnNjcmVlbiA9ICdnYW1lb3Zlcic7XG4gICAgICAgIHRoaXMudWkuc2hvd1ZpY3RvcnkodGhpcy5lbGFwc2VkVGltZSwgdGhpcy5wb3NzZXNzaW9uc0NvdW50KTtcbiAgICAgICAgdGhpcy5zeW5jV2luZG93U3RhdGUoKTtcbiAgICAgIH1cbiAgICAgIHJldHVybjtcbiAgICB9XG5cbiAgICBpZiAodGhpcy5zY3JlZW4gIT09ICdwbGF5aW5nJykge1xuICAgICAgcmV0dXJuO1xuICAgIH1cblxuICAgIHRoaXMuZWxhcHNlZFRpbWUgKz0gZHQ7XG4gICAgdGhpcy51aS51cGRhdGVUb2FzdChkdCk7XG5cbiAgICAvLyBDb29sZG93bnMgJiB0aW1lcnNcbiAgICBmb3IgKGNvbnN0IGsgb2YgWydlY2hvJywgJ2ZveCcsICdodW1hbicsICdzdG9uZWJhY2snXSBhcyBjb25zdCkge1xuICAgICAgaWYgKHRoaXMuYWJpbGl0eUNvb2xkb3duc1trXSA+IDApIHtcbiAgICAgICAgdGhpcy5hYmlsaXR5Q29vbGRvd25zW2tdID0gTWF0aC5tYXgoMCwgdGhpcy5hYmlsaXR5Q29vbGRvd25zW2tdIC0gZHQpO1xuICAgICAgfVxuICAgIH1cbiAgICBpZiAodGhpcy5zY2VudFRpbWVyID4gMCkge1xuICAgICAgdGhpcy5zY2VudFRpbWVyID0gTWF0aC5tYXgoMCwgdGhpcy5zY2VudFRpbWVyIC0gZHQpO1xuICAgICAgaWYgKHRoaXMuc2NlbnRUaW1lciA8PSAwKSB7XG4gICAgICAgIHRoaXMudWkudXBkYXRlQXVyYSh0aGlzLmFjdGl2ZUJvZHksIGZhbHNlKTtcbiAgICAgIH1cbiAgICB9XG4gICAgaWYgKHRoaXMuY2FtU2hha2UgPiAwKSB7XG4gICAgICB0aGlzLmNhbVNoYWtlID0gTWF0aC5tYXgoMCwgdGhpcy5jYW1TaGFrZSAtIGR0ICogMS42KTtcbiAgICB9XG5cbiAgICAvLyBQb3NzZXNzaW9uIHRyYW5zaXRpb24gYXJjXG4gICAgaWYgKHRoaXMudHJhbnNpdGlvbi5hY3RpdmUpIHtcbiAgICAgIGNvbnN0IHRyID0gdGhpcy50cmFuc2l0aW9uO1xuICAgICAgdHIucHJvZ3Jlc3MgPSBNYXRoLm1pbigxLCB0ci5wcm9ncmVzcyArIGR0IC8gdHIuZHVyYXRpb24pO1xuICAgICAgY29uc3QgZWFzZSA9IHRyLnByb2dyZXNzIDwgMC41XG4gICAgICAgID8gMiAqIHRyLnByb2dyZXNzICogdHIucHJvZ3Jlc3NcbiAgICAgICAgOiAxIC0gTWF0aC5wb3coLTIgKiB0ci5wcm9ncmVzcyArIDIsIDIpIC8gMjtcblxuICAgICAgaWYgKHRyLnRvSG9zdCkge1xuICAgICAgICB0ci50YXJnZXRQb3MuY29weSh0ci50b0hvc3QucG9zaXRpb24pLmFkZChuZXcgVEhSRUUuVmVjdG9yMygwLCB0ci50b0hvc3QuY29uZmlnLmhlaWdodCAqIDAuNjUsIDApKTtcbiAgICAgIH1cbiAgICAgIGNvbnN0IGFyY1BvcyA9IG5ldyBUSFJFRS5WZWN0b3IzKCkubGVycFZlY3RvcnModHIuZnJvbVBvcywgdHIudGFyZ2V0UG9zLCBlYXNlKTtcbiAgICAgIGFyY1Bvcy55ICs9IE1hdGguc2luKHRyLnByb2dyZXNzICogTWF0aC5QSSkgKiAxLjY7XG4gICAgICB0aGlzLmVjaG9WaXN1YWwudXBkYXRlKGR0LCBhcmNQb3MsIDEuNSk7XG4gICAgICB0aGlzLmNhbUZvY3VzUG9zLmxlcnAoYXJjUG9zLCBNYXRoLm1pbigxLCBkdCAqIDEwKSk7XG4gICAgICB0aGlzLnVwZGF0ZUNhbWVyYShkdCk7XG5cbiAgICAgIGlmICh0ci5wcm9ncmVzcyA+PSAxKSB7XG4gICAgICAgIHRoaXMuY29tcGxldGVUcmFuc2l0aW9uKCk7XG4gICAgICB9XG4gICAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICAgICAgcmV0dXJuO1xuICAgIH1cblxuICAgIC8vIEFjdGl2ZSBib2R5IG1vdmVtZW50XG4gICAgdGhpcy51cGRhdGVQbGF5ZXJNb3ZlbWVudChkdCk7XG5cbiAgICAvLyBVcGRhdGUgYWxsIGxpdmluZyBob3N0cyAoQUkgZm9yIHVucG9zc2Vzc2VkLCBhbmltYXRpb25zIGZvciBhbGwpXG4gICAgZm9yIChjb25zdCBoIG9mIHRoaXMuaG9zdExpc3QpIHtcbiAgICAgIGlmICghaC5pc1Bvc3Nlc3NlZCkge1xuICAgICAgICBoLnVwZGF0ZUF1dG9ub21vdXNBSShcbiAgICAgICAgICBkdCxcbiAgICAgICAgICAoeCwgeikgPT4gdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KHgsIHopLFxuICAgICAgICAgIChwLCByLCBodCwgY2YsIGllKSA9PiB0aGlzLndvcmxkLnJlc29sdmVDb2xsaXNpb24ocCwgciwgaHQsIGNmLCBpZSlcbiAgICAgICAgKTtcbiAgICAgIH1cbiAgICAgIGNvbnN0IGhTcGVlZCA9IE1hdGguaHlwb3QoaC52ZWxvY2l0eS54LCBoLnZlbG9jaXR5LnopO1xuICAgICAgY29uc3Qgc3ByaW50aW5nID0gaC5pc1Bvc3Nlc3NlZCAmJiAodGhpcy5rZXlzLmhhcygnU2hpZnRMZWZ0JykgfHwgdGhpcy5rZXlzLmhhcygnU2hpZnRSaWdodCcpKTtcbiAgICAgIGgudXBkYXRlQW5pbWF0aW9uKGR0LCBoU3BlZWQsIHNwcmludGluZyk7XG4gICAgfVxuXG4gICAgaWYgKHRoaXMuYWN0aXZlQm9keSA9PT0gJ2VjaG8nKSB7XG4gICAgICB0aGlzLmVjaG9WaXN1YWwuc2V0VmlzaWJsZSh0cnVlKTtcbiAgICAgIHRoaXMuZWNob1Zpc3VhbC51cGRhdGUoZHQsIHRoaXMuZWNob1BvcywgMS4wKTtcbiAgICB9XG5cbiAgICAvLyBDaGVjayBtaXNzaW9uIHN0YWdlIHRyYW5zaXRpb25zXG4gICAgdGhpcy51cGRhdGVNaXNzaW9uUHJvZ3Jlc3MoKTtcblxuICAgIC8vIFVwZGF0ZSBwb3NzZXNzaW9uIHRhcmdldGluZyAmIGNvbnRleHR1YWwgcHJvbXB0XG4gICAgdGhpcy51cGRhdGVUYXJnZXRpbmdBbmRQcm9tcHRzKGR0KTtcblxuICAgIC8vIFVwZGF0ZSB0aGlyZC1wZXJzb24gY2FtZXJhIHdpdGggY29sbGlzaW9uIGF2b2lkYW5jZVxuICAgIHRoaXMudXBkYXRlQ2FtZXJhKGR0KTtcblxuICAgIC8vIFVwZGF0ZSBzdW4gc2hhZG93IGZydXN0dW0gYXJvdW5kIGFjdGl2ZSBjaGFyYWN0ZXJcbiAgICB0aGlzLnVwZGF0ZVN1blNoYWRvd0ZvY3VzKHRoaXMuZ2V0QWN0aXZlUG9zaXRpb24oKSk7XG5cbiAgICAvLyBVcGRhdGUgSFVEIGNvbXBhc3MgJiBhYmlsaXR5IGNvb2xkb3duIGJhclxuICAgIGNvbnN0IGFjdGl2ZVBvcyA9IHRoaXMuZ2V0QWN0aXZlUG9zaXRpb24oKTtcbiAgICBjb25zdCBvYmpQb3MgPSB0aGlzLmdldEN1cnJlbnRPYmplY3RpdmVQb3NpdGlvbigpO1xuICAgIGNvbnN0IG9iakFuZ2xlID0gTWF0aC5hdGFuMihvYmpQb3MueCAtIGFjdGl2ZVBvcy54LCAtKG9ialBvcy56IC0gYWN0aXZlUG9zLnopKTtcbiAgICB0aGlzLnVpLnVwZGF0ZUNvbXBhc3ModGhpcy5jYW1ZYXcsIG9iakFuZ2xlKTtcblxuICAgIGNvbnN0IGNmZyA9IEJPRFlfQ09ORklHU1t0aGlzLmFjdGl2ZUJvZHldO1xuICAgIGNvbnN0IHJlYWR5RnJhYyA9IDEgLSB0aGlzLmFiaWxpdHlDb29sZG93bnNbdGhpcy5hY3RpdmVCb2R5XSAvIGNmZy5hYmlsaXR5Q29vbGRvd247XG4gICAgdGhpcy51aS51cGRhdGVBYmlsaXR5Q29vbGRvd24ocmVhZHlGcmFjKTtcblxuICAgIHRoaXMuc3luY1dpbmRvd1N0YXRlKCk7XG4gIH1cblxuICBwcml2YXRlIHVwZGF0ZVBsYXllck1vdmVtZW50KGR0OiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBjZmcgPSBCT0RZX0NPTkZJR1NbdGhpcy5hY3RpdmVCb2R5XTtcbiAgICBjb25zdCBncCA9IHRoaXMucG9sbEhhcmR3YXJlR2FtZXBhZChkdCk7XG5cbiAgICBsZXQgaW5YID0gZ3AubW92ZVg7XG4gICAgbGV0IGluWiA9IGdwLm1vdmVaO1xuICAgIGlmICh0aGlzLmtleXMuaGFzKCdLZXlXJykgfHwgdGhpcy5rZXlzLmhhcygnQXJyb3dVcCcpKSBpblogLT0gMTtcbiAgICBpZiAodGhpcy5rZXlzLmhhcygnS2V5UycpIHx8IHRoaXMua2V5cy5oYXMoJ0Fycm93RG93bicpKSBpblogKz0gMTtcbiAgICBpZiAodGhpcy5rZXlzLmhhcygnS2V5QScpIHx8IHRoaXMua2V5cy5oYXMoJ0Fycm93TGVmdCcpKSBpblggLT0gMTtcbiAgICBpZiAodGhpcy5rZXlzLmhhcygnS2V5RCcpIHx8IHRoaXMua2V5cy5oYXMoJ0Fycm93UmlnaHQnKSkgaW5YICs9IDE7XG5cbiAgICBjb25zdCBpbnB1dExlbiA9IE1hdGguaHlwb3QoaW5YLCBpblopO1xuICAgIGlmIChpbnB1dExlbiA+IDEpIHtcbiAgICAgIGluWCAvPSBpbnB1dExlbjtcbiAgICAgIGluWiAvPSBpbnB1dExlbjtcbiAgICB9XG5cbiAgICBjb25zdCBzcHJpbnRpbmcgPVxuICAgICAgZ3Auc3ByaW50IHx8IHRoaXMua2V5cy5oYXMoJ1NoaWZ0TGVmdCcpIHx8IHRoaXMua2V5cy5oYXMoJ1NoaWZ0UmlnaHQnKTtcbiAgICBjb25zdCBtYXhTcGVlZCA9IHNwcmludGluZyA/IGNmZy5zcHJpbnRTcGVlZCA6IGNmZy5tb3ZlU3BlZWQ7XG5cbiAgICAvLyBDYW1lcmEtcmVsYXRpdmUgaG9yaXpvbnRhbCBiYXNpcyAoY2FtWWF3PTAgZmFjZXMgLVopXG4gICAgdGhpcy50bXBGb3J3YXJkLnNldCgtTWF0aC5zaW4odGhpcy5jYW1ZYXcpLCAwLCAtTWF0aC5jb3ModGhpcy5jYW1ZYXcpKTtcbiAgICB0aGlzLnRtcFJpZ2h0LnNldChNYXRoLmNvcyh0aGlzLmNhbVlhdyksIDAsIC1NYXRoLnNpbih0aGlzLmNhbVlhdykpO1xuICAgIHRoaXMudG1wTW92ZS5zZXQoMCwgMCwgMCk7XG4gICAgdGhpcy50bXBNb3ZlLmFkZFNjYWxlZFZlY3Rvcih0aGlzLnRtcEZvcndhcmQsIC1pblopO1xuICAgIHRoaXMudG1wTW92ZS5hZGRTY2FsZWRWZWN0b3IodGhpcy50bXBSaWdodCwgaW5YKTtcblxuICAgIGNvbnN0IGlzTW92aW5nID0gaW5wdXRMZW4gPiAwLjA1O1xuXG4gICAgaWYgKHRoaXMuYWN0aXZlQm9keSA9PT0gJ2VjaG8nKSB7XG4gICAgICBjb25zdCB0YXJnZXRWeCA9IHRoaXMudG1wTW92ZS54ICogbWF4U3BlZWQ7XG4gICAgICBjb25zdCB0YXJnZXRWeiA9IHRoaXMudG1wTW92ZS56ICogbWF4U3BlZWQ7XG4gICAgICBjb25zdCBibGVuZCA9IE1hdGgubWluKDEsIGR0ICogY2ZnLmFjY2VsKTtcbiAgICAgIHRoaXMuZWNob1ZlbC54ICs9ICh0YXJnZXRWeCAtIHRoaXMuZWNob1ZlbC54KSAqIGJsZW5kO1xuICAgICAgdGhpcy5lY2hvVmVsLnogKz0gKHRhcmdldFZ6IC0gdGhpcy5lY2hvVmVsLnopICogYmxlbmQ7XG5cbiAgICAgIHRoaXMuZWNob1Bvcy54ICs9IHRoaXMuZWNob1ZlbC54ICogZHQ7XG4gICAgICB0aGlzLmVjaG9Qb3MueiArPSB0aGlzLmVjaG9WZWwueiAqIGR0O1xuICAgICAgdGhpcy53b3JsZC5yZXNvbHZlQ29sbGlzaW9uKHRoaXMuZWNob1BvcywgY2ZnLnJhZGl1cywgY2ZnLmhlaWdodCwgdHJ1ZSwgdHJ1ZSk7XG5cbiAgICAgIC8vIEdlbnRsZSBmbG9hdGluZyBob3ZlciBoZWlnaHQgYWJvdmUgdGVycmFpbiAob3Igd2F0ZXIgc3VyZmFjZSlcbiAgICAgIGNvbnN0IGdyb3VuZFkgPSBNYXRoLm1heCgtMC4zNSwgdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KHRoaXMuZWNob1Bvcy54LCB0aGlzLmVjaG9Qb3MueikpO1xuICAgICAgY29uc3QgZGVzaXJlZFkgPSBncm91bmRZICsgMS40NTtcbiAgICAgIHRoaXMuZWNob1ZlbC55ICs9IChkZXNpcmVkWSAtIHRoaXMuZWNob1Bvcy55KSAqIDkuMCAqIGR0O1xuICAgICAgdGhpcy5lY2hvVmVsLnkgKj0gTWF0aC5wb3coMC4wOCwgZHQpO1xuICAgICAgdGhpcy5lY2hvUG9zLnkgPSBNYXRoLm1heChncm91bmRZICsgMC42NSwgdGhpcy5lY2hvUG9zLnkgKyB0aGlzLmVjaG9WZWwueSAqIGR0KTtcblxuICAgICAgaWYgKGlzTW92aW5nKSB7XG4gICAgICAgIHRoaXMuZWNob1lhdyA9IE1hdGguYXRhbjIoLXRoaXMudG1wTW92ZS54LCAtdGhpcy50bXBNb3ZlLnopO1xuICAgICAgfVxuICAgICAgcmV0dXJuO1xuICAgIH1cblxuICAgIC8vIFBoeXNpY2FsIExpdmluZyBIb3N0IENvbnRyb2xsZXIgKEZveCwgSHVtYW4gU2NvdXQsIFN0b25lYmFjaylcbiAgICBjb25zdCBob3N0ID0gdGhpcy5ob3N0c1t0aGlzLmFjdGl2ZUJvZHldO1xuICAgIGxldCB0YXJnZXRWeCA9IHRoaXMudG1wTW92ZS54ICogbWF4U3BlZWQ7XG4gICAgbGV0IHRhcmdldFZ6ID0gdGhpcy50bXBNb3ZlLnogKiBtYXhTcGVlZDtcblxuICAgIGlmICh0aGlzLmFjdGl2ZUJvZHkgPT09ICdmb3gnICYmIHRoaXMuZm94RGFzaFRpbWVyID4gMCkge1xuICAgICAgdGhpcy5mb3hEYXNoVGltZXIgPSBNYXRoLm1heCgwLCB0aGlzLmZveERhc2hUaW1lciAtIGR0KTtcbiAgICAgIHRhcmdldFZ4ID0gdGhpcy5mb3hEYXNoRGlyLnggKiAyMC41O1xuICAgICAgdGFyZ2V0VnogPSB0aGlzLmZveERhc2hEaXIueiAqIDIwLjU7XG4gICAgfVxuXG4gICAgY29uc3QgYmxlbmQgPSBNYXRoLm1pbigxLCBkdCAqIChob3N0Lmdyb3VuZGVkID8gY2ZnLmFjY2VsIDogY2ZnLmFjY2VsICogMC4zNSkpO1xuICAgIGhvc3QudmVsb2NpdHkueCArPSAodGFyZ2V0VnggLSBob3N0LnZlbG9jaXR5LngpICogYmxlbmQ7XG4gICAgaG9zdC52ZWxvY2l0eS56ICs9ICh0YXJnZXRWeiAtIGhvc3QudmVsb2NpdHkueikgKiBibGVuZDtcblxuICAgIGhvc3QucG9zaXRpb24ueCArPSBob3N0LnZlbG9jaXR5LnggKiBkdDtcbiAgICBob3N0LnBvc2l0aW9uLnogKz0gaG9zdC52ZWxvY2l0eS56ICogZHQ7XG4gICAgdGhpcy53b3JsZC5yZXNvbHZlQ29sbGlzaW9uKFxuICAgICAgaG9zdC5wb3NpdGlvbixcbiAgICAgIGNmZy5yYWRpdXMsXG4gICAgICBjZmcuaGVpZ2h0LFxuICAgICAgZmFsc2UsXG4gICAgICBmYWxzZSxcbiAgICAgIHRoaXMuYWN0aXZlQm9keSA9PT0gJ3N0b25lYmFjaydcbiAgICApO1xuXG4gICAgLy8gR3Jhdml0eSAmIHRlcnJhaW4gZ3JvdW5kaW5nXG4gICAgY29uc3QgZ3JvdW5kWSA9IHRoaXMud29ybGQuZ2V0VGVycmFpbkhlaWdodChob3N0LnBvc2l0aW9uLngsIGhvc3QucG9zaXRpb24ueik7XG4gICAgaG9zdC52ZWxvY2l0eS55IC09IGNmZy5ncmF2aXR5ICogZHQ7XG4gICAgaG9zdC5wb3NpdGlvbi55ICs9IGhvc3QudmVsb2NpdHkueSAqIGR0O1xuXG4gICAgaWYgKGhvc3QucG9zaXRpb24ueSA8PSBncm91bmRZKSB7XG4gICAgICBpZiAoIWhvc3QuZ3JvdW5kZWQgJiYgaG9zdC52ZWxvY2l0eS55IDwgLTMuNSkge1xuICAgICAgICBob3N0LnRyaWdnZXJMYW5kaW5nKCk7XG4gICAgICAgIHRoaXMuYXVkaW8ucGxheUZvb3RzdGVwKHRoaXMuYWN0aXZlQm9keSwgdHJ1ZSk7XG4gICAgICAgIGlmICh0aGlzLmFjdGl2ZUJvZHkgPT09ICdzdG9uZWJhY2snKSB0aGlzLmNhbVNoYWtlID0gTWF0aC5tYXgodGhpcy5jYW1TaGFrZSwgMC4yNSk7XG4gICAgICB9XG4gICAgICBob3N0LnBvc2l0aW9uLnkgPSBncm91bmRZO1xuICAgICAgaG9zdC52ZWxvY2l0eS55ID0gMDtcbiAgICAgIGhvc3QuZ3JvdW5kZWQgPSB0cnVlO1xuICAgIH0gZWxzZSBpZiAoaG9zdC5wb3NpdGlvbi55ID4gZ3JvdW5kWSArIDAuMTgpIHtcbiAgICAgIGhvc3QuZ3JvdW5kZWQgPSBmYWxzZTtcbiAgICB9XG5cbiAgICAvLyBTbW9vdGggY2hhcmFjdGVyIHJvdGF0aW9uIHRvd2FyZCBtb3ZlbWVudCB2ZWN0b3IgKC1aIGZvcndhcmQpXG4gICAgaWYgKGlzTW92aW5nKSB7XG4gICAgICBjb25zdCB0YXJnZXRZYXcgPSBNYXRoLmF0YW4yKC10aGlzLnRtcE1vdmUueCwgLXRoaXMudG1wTW92ZS56KTtcbiAgICAgIGxldCBkaWZmID0gdGFyZ2V0WWF3IC0gaG9zdC55YXc7XG4gICAgICB3aGlsZSAoZGlmZiA+IE1hdGguUEkpIGRpZmYgLT0gTWF0aC5QSSAqIDI7XG4gICAgICB3aGlsZSAoZGlmZiA8IC1NYXRoLlBJKSBkaWZmICs9IE1hdGguUEkgKiAyO1xuICAgICAgaG9zdC55YXcgKz0gZGlmZiAqIE1hdGgubWluKDEsIGR0ICogY2ZnLnR1cm5TcGVlZCk7XG4gICAgfVxuXG4gICAgLy8gQm9keS1zcGVjaWZpYyBmb290c3RlcHMgJiBTdG9uZWJhY2sgaGVhdnkgc3RlcCBzaGFrZVxuICAgIGNvbnN0IHNwZWVkID0gTWF0aC5oeXBvdChob3N0LnZlbG9jaXR5LngsIGhvc3QudmVsb2NpdHkueik7XG4gICAgaWYgKGhvc3QuZ3JvdW5kZWQgJiYgc3BlZWQgPiAwLjgpIHtcbiAgICAgIGNvbnN0IGludGVydmFsID0gY2ZnLnN0ZXBJbnRlcnZhbCAvIChzcHJpbnRpbmcgPyAxLjI4IDogMS4wKTtcbiAgICAgIHRoaXMuc3RlcFRpbWVyICs9IGR0O1xuICAgICAgaWYgKHRoaXMuc3RlcFRpbWVyID49IGludGVydmFsKSB7XG4gICAgICAgIHRoaXMuc3RlcFRpbWVyID0gMDtcbiAgICAgICAgdGhpcy5hdWRpby5wbGF5Rm9vdHN0ZXAodGhpcy5hY3RpdmVCb2R5LCBzcHJpbnRpbmcpO1xuICAgICAgICBpZiAodGhpcy5hY3RpdmVCb2R5ID09PSAnc3RvbmViYWNrJykge1xuICAgICAgICAgIHRoaXMuY2FtU2hha2UgPSBNYXRoLm1heCh0aGlzLmNhbVNoYWtlLCBzcHJpbnRpbmcgPyAwLjE2IDogMC4wOSk7XG4gICAgICAgIH1cbiAgICAgIH1cbiAgICB9IGVsc2Uge1xuICAgICAgdGhpcy5zdGVwVGltZXIgPSBjZmcuc3RlcEludGVydmFsICogMC42O1xuICAgIH1cbiAgfVxuXG4gIHByaXZhdGUgdXBkYXRlTWlzc2lvblByb2dyZXNzKCk6IHZvaWQge1xuICAgIGNvbnN0IHBvcyA9IHRoaXMuZ2V0QWN0aXZlUG9zaXRpb24oKTtcblxuICAgIC8vIFN0YWdlIDEgLT4gU3RhZ2UgMiB3aGVuIEZveCBzbGlwcyBub3J0aCB0aHJvdWdoIHRoZSByb2NreSBidXJyb3cgKHogPCAwKVxuICAgIGlmICh0aGlzLnN0YWdlID09PSAxICYmICF0aGlzLmZveFBhc3NlZFR1bm5lbCAmJiBwb3MueiA8IDAuNSkge1xuICAgICAgdGhpcy5mb3hQYXNzZWRUdW5uZWwgPSB0cnVlO1xuICAgICAgdGhpcy5zdGFnZSA9IDI7XG4gICAgICB0aGlzLnVpLnVwZGF0ZVN0YWdlKDIpO1xuICAgICAgdGhpcy51aS5zaG93VG9hc3QoJ1lvdSBzbGlwcGVkIHRocm91Z2ggdGhlIGhpZGRlbiBidXJyb3chIEZpbmQgdGhlIEh1bWFuIFNjb3V0IGluIHRoZSBydWlucy4nLCAzLjYpO1xuICAgICAgdGhpcy5zYXZlQ2hlY2twb2ludCgpO1xuICAgIH1cbiAgfVxuXG4gIHByaXZhdGUgdXBkYXRlVGFyZ2V0aW5nQW5kUHJvbXB0cyhkdDogbnVtYmVyKTogdm9pZCB7XG4gICAgY29uc3QgYWN0aXZlUG9zID0gdGhpcy5nZXRBY3RpdmVQb3NpdGlvbigpO1xuICAgIGNvbnN0IGNhbURpciA9IG5ldyBUSFJFRS5WZWN0b3IzKCk7XG4gICAgdGhpcy5jYW1lcmEuZ2V0V29ybGREaXJlY3Rpb24oY2FtRGlyKTtcblxuICAgIGxldCBiZXN0SG9zdDogSG9zdEVudGl0eSB8IG51bGwgPSBudWxsO1xuICAgIGxldCBiZXN0U2NvcmUgPSBJbmZpbml0eTtcblxuICAgIGZvciAoY29uc3QgaCBvZiB0aGlzLmhvc3RMaXN0KSB7XG4gICAgICBpZiAoaC5pc1Bvc3Nlc3NlZCkge1xuICAgICAgICBoLnNldFRhcmdldGVkKGZhbHNlLCBkdCk7XG4gICAgICAgIGNvbnRpbnVlO1xuICAgICAgfVxuICAgICAgY29uc3QgZGlzdCA9IGFjdGl2ZVBvcy5kaXN0YW5jZVRvKGgucG9zaXRpb24pO1xuICAgICAgaWYgKGRpc3QgPD0gMTAuNSkge1xuICAgICAgICBjb25zdCB0b0hvc3QgPSBoLnBvc2l0aW9uLmNsb25lKCkuc3ViKHRoaXMuY2FtZXJhLnBvc2l0aW9uKS5ub3JtYWxpemUoKTtcbiAgICAgICAgY29uc3QgZG90ID0gY2FtRGlyLmRvdCh0b0hvc3QpO1xuICAgICAgICBpZiAoZG90ID4gMC4zMiB8fCBkaXN0IDwgNC41KSB7XG4gICAgICAgICAgY29uc3Qgc2NvcmUgPSBkaXN0IC0gZG90ICogMy41O1xuICAgICAgICAgIGlmIChzY29yZSA8IGJlc3RTY29yZSkge1xuICAgICAgICAgICAgYmVzdFNjb3JlID0gc2NvcmU7XG4gICAgICAgICAgICBiZXN0SG9zdCA9IGg7XG4gICAgICAgICAgfVxuICAgICAgICB9XG4gICAgICB9XG4gICAgICBoLnNldFRhcmdldGVkKGZhbHNlLCBkdCk7XG4gICAgfVxuXG4gICAgdGhpcy50YXJnZXRlZEhvc3QgPSBiZXN0SG9zdDtcbiAgICBpZiAoYmVzdEhvc3QpIHtcbiAgICAgIGJlc3RIb3N0LnNldFRhcmdldGVkKHRydWUsIGR0KTtcbiAgICAgIHRoaXMudWkuc2V0Q29udGV4dFByb21wdCgnRScsIGBQb3NzZXNzICR7YmVzdEhvc3QuY29uZmlnLm5hbWV9YCk7XG4gICAgICByZXR1cm47XG4gICAgfVxuXG4gICAgLy8gU2Vjb25kYXJ5IGNvbnRleHR1YWwgaW50ZXJhY3Rpb24gcHJvbXB0cyAoUnVuZSBQZWRlc3RhbCwgQ3JhY2tlZCBXYWxsLCBTYW5jdHVhcnkgQWx0YXIpXG4gICAgaWYgKHRoaXMuYWN0aXZlQm9keSA9PT0gJ2h1bWFuJyAmJiAhdGhpcy53b3JsZC5nYXRlT3Blbikge1xuICAgICAgaWYgKE1hdGguaHlwb3QoYWN0aXZlUG9zLnggLSB0aGlzLndvcmxkLnJ1bmVQZWRlc3RhbFBvcy54LCBhY3RpdmVQb3MueiAtIHRoaXMud29ybGQucnVuZVBlZGVzdGFsUG9zLnopIDwgNS4wKSB7XG4gICAgICAgIHRoaXMudWkuc2V0Q29udGV4dFByb21wdCgnRicsICdBY3RpdmF0ZSBBbmNpZW50IFJ1bmUgTWVjaGFuaXNtJyk7XG4gICAgICAgIHJldHVybjtcbiAgICAgIH1cbiAgICB9XG4gICAgaWYgKHRoaXMuYWN0aXZlQm9keSA9PT0gJ3N0b25lYmFjaycgJiYgIXRoaXMud29ybGQud2FsbFNoYXR0ZXJlZCkge1xuICAgICAgaWYgKE1hdGguaHlwb3QoYWN0aXZlUG9zLnggLSB0aGlzLndvcmxkLmNyYWNrZWRXYWxsUG9zLngsIGFjdGl2ZVBvcy56IC0gdGhpcy53b3JsZC5jcmFja2VkV2FsbFBvcy56KSA8IDcuMikge1xuICAgICAgICB0aGlzLnVpLnNldENvbnRleHRQcm9tcHQoJ0YnLCAnU2hhdHRlciBDcmFja2VkIFN0b25lIFdhbGwnKTtcbiAgICAgICAgcmV0dXJuO1xuICAgICAgfVxuICAgIH1cbiAgICBpZiAodGhpcy53b3JsZC53YWxsU2hhdHRlcmVkKSB7XG4gICAgICBpZiAoTWF0aC5oeXBvdChhY3RpdmVQb3MueCAtIHRoaXMud29ybGQuc2FuY3R1YXJ5UG9zLngsIGFjdGl2ZVBvcy56IC0gdGhpcy53b3JsZC5zYW5jdHVhcnlQb3MueikgPCA2LjIpIHtcbiAgICAgICAgdGhpcy51aS5zZXRDb250ZXh0UHJvbXB0KCdGJywgJ0F3YWtlbiB0aGUgU2FuY3R1YXJ5Jyk7XG4gICAgICAgIHJldHVybjtcbiAgICAgIH1cbiAgICB9XG5cbiAgICB0aGlzLnVpLnNldENvbnRleHRQcm9tcHQobnVsbCwgbnVsbCk7XG4gIH1cblxuICBwcml2YXRlIHVwZGF0ZUNhbWVyYShkdDogbnVtYmVyKTogdm9pZCB7XG4gICAgY29uc3QgY2ZnID0gQk9EWV9DT05GSUdTW3RoaXMuYWN0aXZlQm9keV07XG4gICAgY29uc3QgZGVzaXJlZERpc3QgPSBNYXRoLm1heChcbiAgICAgIGNmZy5jYW1lcmFNaW5EaXN0LFxuICAgICAgTWF0aC5taW4oY2ZnLmNhbWVyYU1heERpc3QsIGNmZy5jYW1lcmFEaXN0YW5jZSAqIHRoaXMuY2FtWm9vbUZhY3RvcilcbiAgICApO1xuXG4gICAgY29uc3QgbGVycFJhdGUgPSBNYXRoLm1pbigxLCBkdCAqIDYuNSk7XG4gICAgdGhpcy5jdXJDYW1EaXN0ICs9IChkZXNpcmVkRGlzdCAtIHRoaXMuY3VyQ2FtRGlzdCkgKiBsZXJwUmF0ZTtcbiAgICB0aGlzLmN1ckNhbUhlaWdodCArPSAoY2ZnLmNhbWVyYUhlaWdodCAtIHRoaXMuY3VyQ2FtSGVpZ2h0KSAqIGxlcnBSYXRlO1xuICAgIGlmIChNYXRoLmFicyh0aGlzLmN1ckNhbUZvdiAtIGNmZy5jYW1lcmFGb3YpID4gMC4wNSkge1xuICAgICAgdGhpcy5jdXJDYW1Gb3YgKz0gKGNmZy5jYW1lcmFGb3YgLSB0aGlzLmN1ckNhbUZvdikgKiBsZXJwUmF0ZTtcbiAgICAgIHRoaXMuY2FtZXJhLmZvdiA9IHRoaXMuY3VyQ2FtRm92O1xuICAgICAgdGhpcy5jYW1lcmEudXBkYXRlUHJvamVjdGlvbk1hdHJpeCgpO1xuICAgIH1cblxuICAgIGlmICghdGhpcy50cmFuc2l0aW9uLmFjdGl2ZSkge1xuICAgICAgY29uc3QgcCA9IHRoaXMuZ2V0QWN0aXZlUG9zaXRpb24oKTtcbiAgICAgIHRoaXMudG1wQ2FtVGFyZ2V0LnNldChwLngsIHAueSArIHRoaXMuY3VyQ2FtSGVpZ2h0LCBwLnopO1xuICAgICAgdGhpcy5jYW1Gb2N1c1Bvcy5sZXJwKHRoaXMudG1wQ2FtVGFyZ2V0LCBNYXRoLm1pbigxLCBkdCAqIDEyKSk7XG4gICAgfVxuXG4gICAgLy8gU3BoZXJpY2FsIG9mZnNldCBiZWhpbmQgcGxheWVyXG4gICAgY29uc3QgY29zUGl0Y2ggPSBNYXRoLmNvcyh0aGlzLmNhbVBpdGNoKTtcbiAgICBjb25zdCBzaW5QaXRjaCA9IE1hdGguc2luKHRoaXMuY2FtUGl0Y2gpO1xuICAgIGNvbnN0IG9mZnNldFggPSBNYXRoLnNpbih0aGlzLmNhbVlhdykgKiBjb3NQaXRjaCAqIHRoaXMuY3VyQ2FtRGlzdDtcbiAgICBjb25zdCBvZmZzZXRZID0gc2luUGl0Y2ggKiB0aGlzLmN1ckNhbURpc3Q7XG4gICAgY29uc3Qgb2Zmc2V0WiA9IE1hdGguY29zKHRoaXMuY2FtWWF3KSAqIGNvc1BpdGNoICogdGhpcy5jdXJDYW1EaXN0O1xuXG4gICAgdGhpcy50bXBDYW1EZXNpcmVkLnNldChcbiAgICAgIHRoaXMuY2FtRm9jdXNQb3MueCArIG9mZnNldFgsXG4gICAgICB0aGlzLmNhbUZvY3VzUG9zLnkgKyBvZmZzZXRZLFxuICAgICAgdGhpcy5jYW1Gb2N1c1Bvcy56ICsgb2Zmc2V0WlxuICAgICk7XG5cbiAgICAvLyBDYW1lcmEgY29sbGlzaW9uIHJheWNhc3QgYWdhaW5zdCB3b3JsZCB3YWxscy90ZXJyYWluIHNvIGl0IG5ldmVyIGNsaXBzIVxuICAgIHRoaXMudG1wUmF5RGlyLnN1YlZlY3RvcnModGhpcy50bXBDYW1EZXNpcmVkLCB0aGlzLmNhbUZvY3VzUG9zKTtcbiAgICBjb25zdCBkZXNpcmVkTGVuID0gdGhpcy50bXBSYXlEaXIubGVuZ3RoKCk7XG4gICAgbGV0IGZpbmFsRGlzdCA9IGRlc2lyZWRMZW47XG5cbiAgICBpZiAoZGVzaXJlZExlbiA+IDAuMSkge1xuICAgICAgdGhpcy50bXBSYXlEaXIuZGl2aWRlU2NhbGFyKGRlc2lyZWRMZW4pO1xuICAgICAgdGhpcy5jYW1lcmFSYXljYXN0ZXIuc2V0KHRoaXMuY2FtRm9jdXNQb3MsIHRoaXMudG1wUmF5RGlyKTtcbiAgICAgIHRoaXMuY2FtZXJhUmF5Y2FzdGVyLm5lYXIgPSAwLjI1O1xuICAgICAgdGhpcy5jYW1lcmFSYXljYXN0ZXIuZmFyID0gZGVzaXJlZExlbjtcbiAgICAgIGNvbnN0IGhpdHMgPSB0aGlzLmNhbWVyYVJheWNhc3Rlci5pbnRlcnNlY3RPYmplY3RzKHRoaXMud29ybGQuY2FtZXJhUmF5TWVzaGVzLCBmYWxzZSk7XG4gICAgICBpZiAoaGl0cy5sZW5ndGggPiAwICYmIGhpdHNbMF0uZGlzdGFuY2UgPCBmaW5hbERpc3QpIHtcbiAgICAgICAgZmluYWxEaXN0ID0gTWF0aC5tYXgoMS4yNSwgaGl0c1swXS5kaXN0YW5jZSAtIDAuMzUpO1xuICAgICAgfVxuICAgIH1cblxuICAgIHRoaXMuY2FtZXJhLnBvc2l0aW9uLmNvcHkodGhpcy5jYW1Gb2N1c1BvcykuYWRkU2NhbGVkVmVjdG9yKHRoaXMudG1wUmF5RGlyLCBmaW5hbERpc3QpO1xuXG4gICAgLy8gS2VlcCBjYW1lcmEgY2xlYW5seSBhYm92ZSB0ZXJyYWluIGZsb29yXG4gICAgY29uc3QgY2FtR3JvdW5kID0gdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KHRoaXMuY2FtZXJhLnBvc2l0aW9uLngsIHRoaXMuY2FtZXJhLnBvc2l0aW9uLnopICsgMC40NTtcbiAgICBpZiAodGhpcy5jYW1lcmEucG9zaXRpb24ueSA8IGNhbUdyb3VuZCkge1xuICAgICAgdGhpcy5jYW1lcmEucG9zaXRpb24ueSA9IGNhbUdyb3VuZDtcbiAgICB9XG5cbiAgICAvLyBBcHBseSBoZWF2eSBTdG9uZWJhY2sgY2FtZXJhIHNoYWtlXG4gICAgaWYgKHRoaXMuY2FtU2hha2UgPiAwLjAwNSkge1xuICAgICAgY29uc3QgcyA9IHRoaXMuY2FtU2hha2UgKiAwLjIyO1xuICAgICAgdGhpcy5jYW1lcmEucG9zaXRpb24ueCArPSAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiBzO1xuICAgICAgdGhpcy5jYW1lcmEucG9zaXRpb24ueSArPSAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiBzO1xuICAgIH1cblxuICAgIHRoaXMuY2FtZXJhLmxvb2tBdCh0aGlzLmNhbUZvY3VzUG9zKTtcbiAgfVxuXG4gIHByaXZhdGUgdXBkYXRlU3VuU2hhZG93Rm9jdXMocG9zOiBUSFJFRS5WZWN0b3IzKTogdm9pZCB7XG4gICAgdGhpcy5zdW5MaWdodC5wb3NpdGlvbi5zZXQocG9zLnggKyAyNiwgcG9zLnkgKyA0MiwgcG9zLnogKyAyMik7XG4gICAgdGhpcy5zdW5MaWdodC50YXJnZXQucG9zaXRpb24uY29weShwb3MpO1xuICAgIHRoaXMuc3VuTGlnaHQudGFyZ2V0LnVwZGF0ZU1hdHJpeFdvcmxkKCk7XG4gIH1cblxuICBwcml2YXRlIGdldEN1cnJlbnRPYmplY3RpdmVQb3NpdGlvbigpOiBUSFJFRS5WZWN0b3IzIHtcbiAgICBpZiAodGhpcy5zdGFnZSA9PT0gMSkge1xuICAgICAgcmV0dXJuIHRoaXMuYWN0aXZlQm9keSA9PT0gJ2ZveCcgPyB0aGlzLndvcmxkLmZveFR1bm5lbEVudHJhbmNlIDogdGhpcy5ob3N0cy5mb3gucG9zaXRpb247XG4gICAgfVxuICAgIGlmICh0aGlzLnN0YWdlID09PSAyKSB7XG4gICAgICByZXR1cm4gdGhpcy5hY3RpdmVCb2R5ID09PSAnaHVtYW4nID8gdGhpcy53b3JsZC5ydW5lUGVkZXN0YWxQb3MgOiB0aGlzLmhvc3RzLmh1bWFuLnBvc2l0aW9uO1xuICAgIH1cbiAgICBpZiAodGhpcy5zdGFnZSA9PT0gMykge1xuICAgICAgcmV0dXJuIHRoaXMuYWN0aXZlQm9keSA9PT0gJ3N0b25lYmFjaycgPyB0aGlzLndvcmxkLmNyYWNrZWRXYWxsUG9zIDogdGhpcy5ob3N0cy5zdG9uZWJhY2sucG9zaXRpb247XG4gICAgfVxuICAgIHJldHVybiB0aGlzLndvcmxkLnNhbmN0dWFyeVBvcztcbiAgfVxuXG4gIC8vIC0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLVxuICAvLyBERVRFUk1JTklTVElDIERFQlVHIC8gUExBWVRFU1QgSEFORExFICh3aW5kb3cuZ2FtZSlcbiAgLy8gLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tXG4gIHByaXZhdGUgc3luY1dpbmRvd1N0YXRlKCk6IHZvaWQge1xuICAgIGlmICghd2luZG93LmdhbWUpIHJldHVybjtcbiAgICBjb25zdCBwID0gdGhpcy5nZXRBY3RpdmVQb3NpdGlvbigpO1xuICAgIGNvbnN0IHlhdyA9IHRoaXMuYWN0aXZlQm9keSA9PT0gJ2VjaG8nID8gdGhpcy5lY2hvWWF3IDogdGhpcy5ob3N0c1t0aGlzLmFjdGl2ZUJvZHldLnlhdztcbiAgICB3aW5kb3cuZ2FtZS5zdGF0ZSA9IHtcbiAgICAgIHNjcmVlbjogdGhpcy5zY3JlZW4sXG4gICAgICBzY29yZTogKHRoaXMuc3RhZ2UgLSAxKSAqIDI1MCArIHRoaXMucG9zc2Vzc2lvbnNDb3VudCAqIDUwLFxuICAgICAgbGl2ZXM6IDEsXG4gICAgICBzdGFnZTogdGhpcy5zdGFnZSxcbiAgICAgIGFjdGl2ZUJvZHk6IHRoaXMuYWN0aXZlQm9keSxcbiAgICAgIGdhdGVPcGVuOiB0aGlzLndvcmxkLmdhdGVPcGVuLFxuICAgICAgd2FsbFNoYXR0ZXJlZDogdGhpcy53b3JsZC53YWxsU2hhdHRlcmVkLFxuICAgICAgc2NlbnRBY3RpdmU6IHRoaXMuc2NlbnRUaW1lciA+IDAsXG4gICAgICBwb3NzZXNzaW5nOiB0aGlzLnRyYW5zaXRpb24uYWN0aXZlLFxuICAgICAgdGFyZ2V0SG9zdDogdGhpcy50YXJnZXRlZEhvc3QgPyB0aGlzLnRhcmdldGVkSG9zdC5zcGVjaWVzIDogbnVsbCxcbiAgICAgIHBsYXllcjoge1xuICAgICAgICB4OiBNYXRoLnJvdW5kKHAueCAqIDEwMCkgLyAxMDAsXG4gICAgICAgIHk6IE1hdGgucm91bmQocC55ICogMTAwKSAvIDEwMCxcbiAgICAgICAgejogTWF0aC5yb3VuZChwLnogKiAxMDApIC8gMTAwLFxuICAgICAgICB5YXc6IE1hdGgucm91bmQoeWF3ICogMTAwKSAvIDEwMCxcbiAgICAgIH0sXG4gICAgfTtcbiAgfVxuXG4gIHByaXZhdGUgcmVnaXN0ZXJXaW5kb3dIYW5kbGUoKTogdm9pZCB7XG4gICAgY29uc3QgaGFuZGxlOiBHYW1lSGFuZGxlID0ge1xuICAgICAgc3RhdGU6IHtcbiAgICAgICAgc2NyZWVuOiAndGl0bGUnLFxuICAgICAgICBzY29yZTogMCxcbiAgICAgICAgbGl2ZXM6IDEsXG4gICAgICAgIHN0YWdlOiAxLFxuICAgICAgICBhY3RpdmVCb2R5OiAnZWNobycsXG4gICAgICAgIGdhdGVPcGVuOiBmYWxzZSxcbiAgICAgICAgd2FsbFNoYXR0ZXJlZDogZmFsc2UsXG4gICAgICAgIHNjZW50QWN0aXZlOiBmYWxzZSxcbiAgICAgICAgcG9zc2Vzc2luZzogZmFsc2UsXG4gICAgICAgIHRhcmdldEhvc3Q6IG51bGwsXG4gICAgICAgIHBsYXllcjogeyB4OiAwLCB5OiAxLjgsIHo6IDQyLCB5YXc6IDAgfSxcbiAgICAgIH0sXG4gICAgICBzaW06IChzZWNvbmRzOiBudW1iZXIpID0+IHtcbiAgICAgICAgY29uc3Qgc3RlcHMgPSBNYXRoLm1heCgxLCBNYXRoLnJvdW5kKHNlY29uZHMgKiA2MCkpO1xuICAgICAgICBjb25zdCBkdCA9IHNlY29uZHMgLyBzdGVwcztcbiAgICAgICAgZm9yIChsZXQgaSA9IDA7IGkgPCBzdGVwczsgaSsrKSB7XG4gICAgICAgICAgdGhpcy5zdGVwKGR0KTtcbiAgICAgICAgfVxuICAgICAgICB0aGlzLnJlbmRlcmVyLnJlbmRlcih0aGlzLnNjZW5lLCB0aGlzLmNhbWVyYSk7XG4gICAgICB9LFxuICAgICAgcGF1c2U6ICgpID0+IHRoaXMucGF1c2VHYW1lKCksXG4gICAgICByZXN1bWU6ICgpID0+IHRoaXMucmVzdW1lR2FtZSgpLFxuICAgICAgc3RhcnROZXdHYW1lOiAoKSA9PiB0aGlzLnN0YXJ0TmV3R2FtZSgpLFxuICAgICAgdGVsZXBvcnRUb1N0YWdlOiAoc3RhZ2U6IE1pc3Npb25TdGFnZSkgPT4ge1xuICAgICAgICBpZiAodGhpcy5zY3JlZW4gPT09ICd0aXRsZScpIHRoaXMuc3RhcnROZXdHYW1lKCk7XG4gICAgICAgIHRoaXMuc3RhZ2UgPSBzdGFnZTtcbiAgICAgICAgdGhpcy51aS51cGRhdGVTdGFnZShzdGFnZSk7XG4gICAgICAgIGlmIChzdGFnZSA9PT0gMSkge1xuICAgICAgICAgIHRoaXMuZWNob1Bvcy5zZXQoMi41LCB0aGlzLndvcmxkLmdldFRlcnJhaW5IZWlnaHQoMi41LCAyOSkgKyAxLjQ1LCAyOSk7XG4gICAgICAgICAgdGhpcy5hY3RpdmVCb2R5ID0gJ2VjaG8nO1xuICAgICAgICAgIHRoaXMuaG9zdHMuZm94LmlzUG9zc2Vzc2VkID0gZmFsc2U7XG4gICAgICAgICAgdGhpcy5jYW1ZYXcgPSAwO1xuICAgICAgICB9IGVsc2UgaWYgKHN0YWdlID09PSAyKSB7XG4gICAgICAgICAgdGhpcy5mb3hQYXNzZWRUdW5uZWwgPSB0cnVlO1xuICAgICAgICAgIHRoaXMuYWN0aXZlQm9keSA9ICdodW1hbic7XG4gICAgICAgICAgdGhpcy5ob3N0cy5mb3guaXNQb3NzZXNzZWQgPSBmYWxzZTtcbiAgICAgICAgICB0aGlzLmhvc3RzLmh1bWFuLmlzUG9zc2Vzc2VkID0gdHJ1ZTtcbiAgICAgICAgICB0aGlzLmhvc3RzLnN0b25lYmFjay5pc1Bvc3Nlc3NlZCA9IGZhbHNlO1xuICAgICAgICAgIHRoaXMuaG9zdHMuaHVtYW4ucG9zaXRpb24uc2V0KDExLCB0aGlzLndvcmxkLmdldFRlcnJhaW5IZWlnaHQoMTEsIC0xMy41KSwgLTEzLjUpO1xuICAgICAgICAgIHRoaXMuZWNob1Zpc3VhbC5zZXRWaXNpYmxlKGZhbHNlKTtcbiAgICAgICAgICB0aGlzLmNhbVlhdyA9IDAuNjtcbiAgICAgICAgfSBlbHNlIGlmIChzdGFnZSA9PT0gMykge1xuICAgICAgICAgIHRoaXMuZm94UGFzc2VkVHVubmVsID0gdHJ1ZTtcbiAgICAgICAgICB0aGlzLndvcmxkLm9wZW5HYXRlKCk7XG4gICAgICAgICAgdGhpcy5hY3RpdmVCb2R5ID0gJ3N0b25lYmFjayc7XG4gICAgICAgICAgdGhpcy5ob3N0cy5mb3guaXNQb3NzZXNzZWQgPSBmYWxzZTtcbiAgICAgICAgICB0aGlzLmhvc3RzLmh1bWFuLmlzUG9zc2Vzc2VkID0gZmFsc2U7XG4gICAgICAgICAgdGhpcy5ob3N0cy5zdG9uZWJhY2suaXNQb3NzZXNzZWQgPSB0cnVlO1xuICAgICAgICAgIHRoaXMuaG9zdHMuc3RvbmViYWNrLnBvc2l0aW9uLnNldCgtMTMsIHRoaXMud29ybGQuZ2V0VGVycmFpbkhlaWdodCgtMTMsIC00My41KSwgLTQzLjUpO1xuICAgICAgICAgIHRoaXMuZWNob1Zpc3VhbC5zZXRWaXNpYmxlKGZhbHNlKTtcbiAgICAgICAgICB0aGlzLmNhbVlhdyA9IDAuMTtcbiAgICAgICAgfSBlbHNlIGlmIChzdGFnZSA9PT0gNCkge1xuICAgICAgICAgIHRoaXMuZm94UGFzc2VkVHVubmVsID0gdHJ1ZTtcbiAgICAgICAgICB0aGlzLndvcmxkLm9wZW5HYXRlKCk7XG4gICAgICAgICAgdGhpcy53b3JsZC5zaGF0dGVyQ3JhY2tlZFdhbGwoKTtcbiAgICAgICAgICB0aGlzLmFjdGl2ZUJvZHkgPSAnc3RvbmViYWNrJztcbiAgICAgICAgICB0aGlzLmhvc3RzLnN0b25lYmFjay5pc1Bvc3Nlc3NlZCA9IHRydWU7XG4gICAgICAgICAgdGhpcy5ob3N0cy5zdG9uZWJhY2sucG9zaXRpb24uc2V0KC0xNiwgdGhpcy53b3JsZC5nZXRUZXJyYWluSGVpZ2h0KC0xNiwgLTYxLjUpLCAtNjEuNSk7XG4gICAgICAgICAgdGhpcy5lY2hvVmlzdWFsLnNldFZpc2libGUoZmFsc2UpO1xuICAgICAgICAgIHRoaXMuY2FtWWF3ID0gMDtcbiAgICAgICAgfVxuICAgICAgICB0aGlzLnVpLnVwZGF0ZUJvZHkodGhpcy5hY3RpdmVCb2R5KTtcbiAgICAgICAgdGhpcy51aS51cGRhdGVBdXJhKHRoaXMuYWN0aXZlQm9keSwgZmFsc2UpO1xuICAgICAgICB0aGlzLnN0ZXAoMC4wMTYpO1xuICAgICAgICB0aGlzLnJlbmRlcmVyLnJlbmRlcih0aGlzLnNjZW5lLCB0aGlzLmNhbWVyYSk7XG4gICAgICB9LFxuICAgICAgdHJpZ2dlclBvc3Nlc3M6ICgpID0+IHRoaXMudHJpZ2dlclBvc3Nlc3MoKSxcbiAgICAgIHRyaWdnZXJFeGl0OiAoKSA9PiB0aGlzLnRyaWdnZXJFeGl0KCksXG4gICAgICB0cmlnZ2VyQWJpbGl0eTogKCkgPT4gdGhpcy50cmlnZ2VyQWJpbGl0eSgpLFxuICAgIH07XG5cbiAgICB3aW5kb3cuZ2FtZSA9IGhhbmRsZTtcbiAgICB0aGlzLnN5bmNXaW5kb3dTdGF0ZSgpO1xuICB9XG5cbiAgcHVibGljIGRpc3Bvc2UoKTogdm9pZCB7XG4gICAgY2FuY2VsQW5pbWF0aW9uRnJhbWUodGhpcy5yYWZJZCk7XG4gICAgdGhpcy51bnN1YnNjcmliZUF1dG9TYXZlKCk7XG4gIH1cbn1cbiIsICIvKiogQGltcG9ydCB7IE1hdHJpeDQgfSBmcm9tICd0aHJlZScgKi9cbmltcG9ydCB7IEJveDMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBCWVRFU19QRVJfTk9ERSwgVUlOVDMyX1BFUl9OT0RFLCBERUZBVUxUX09QVElPTlMsIEZMT0FUMzJfRVBTSUxPTiB9IGZyb20gJy4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGFycmF5VG9Cb3ggfSBmcm9tICcuLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBJU19MRUFGLCBMRUZUX05PREUsIFJJR0hUX05PREUsIENPVU5ULCBPRkZTRVQgfSBmcm9tICcuL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBidWlsZFBhY2tlZFRyZWUgfSBmcm9tICcuL2J1aWxkL2J1aWxkVHJlZS5qcyc7XG5pbXBvcnQgeyBzaGFwZWNhc3QgYXMgc2hhcGVjYXN0RnVuYyB9IGZyb20gJy4vY2FzdC9zaGFwZWNhc3QuanMnO1xuaW1wb3J0IHsgYnZoY2FzdCB9IGZyb20gJy4vY2FzdC9idmhjYXN0LmpzJztcbmltcG9ydCB7IEJWSFRyYXZlcnNhbEhlbHBlciB9IGZyb20gJy4vQlZIVHJhdmVyc2FsSGVscGVyLmpzJztcblxuY29uc3QgX3RlbXBCb3ggPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IF90ZW1wQnVmZmVyID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIDYgKTtcblxuLyoqXG4gKiBAY2FsbGJhY2sgQm91bmRzVHJhdmVyc2VPcmRlckNhbGxiYWNrXG4gKiBAcGFyYW0ge0JveDN9IGJveFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuXG4vKipcbiAqIEBjYWxsYmFjayBJbnRlcnNlY3RzQm91bmRzQ2FsbGJhY2tcbiAqIEBwYXJhbSB7Qm94M30gYm94XG4gKiBAcGFyYW0ge2Jvb2xlYW59IGlzTGVhZlxuICogQHBhcmFtIHtudW1iZXJ8dW5kZWZpbmVkfSBzY29yZVxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoXG4gKiBAcGFyYW0ge251bWJlcn0gbm9kZUluZGV4XG4gKiBAcmV0dXJucyB7bnVtYmVyfVxuICovXG5cbi8qKlxuICogQGNhbGxiYWNrIEludGVyc2VjdHNSYW5nZUNhbGxiYWNrXG4gKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG4gKiBAcGFyYW0ge251bWJlcn0gY291bnRcbiAqIEBwYXJhbSB7Ym9vbGVhbn0gY29udGFpbmVkXG4gKiBAcGFyYW0ge251bWJlcn0gZGVwdGhcbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXhcbiAqIEBwYXJhbSB7Qm94M30gYm94XG4gKiBAcmV0dXJucyB7Ym9vbGVhbn1cbiAqL1xuXG4vKipcbiAqIEBjYWxsYmFjayBJbnRlcnNlY3RzUmFuZ2VzQ2FsbGJhY2tcbiAqIEBwYXJhbSB7bnVtYmVyfSBvZmZzZXQxXG4gKiBAcGFyYW0ge251bWJlcn0gY291bnQxXG4gKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0MlxuICogQHBhcmFtIHtudW1iZXJ9IGNvdW50MlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoMVxuICogQHBhcmFtIHtudW1iZXJ9IG5vZGVJbmRleDFcbiAqIEBwYXJhbSB7bnVtYmVyfSBkZXB0aDJcbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXgyXG4gKiBAcmV0dXJucyB7Ym9vbGVhbn1cbiAqL1xuXG4vKipcbiAqIEFic3RyYWN0IGJhc2UgY2xhc3MgZm9yIEJWSCBpbXBsZW1lbnRhdGlvbnMuIFByb3ZpZGVzIGNvcmUgdHJlZSB0cmF2ZXJzYWwgYW5kIHNwYXRpYWwgcXVlcnlcbiAqIG1ldGhvZHMuIFN1YmNsYXNzZXMgaW1wbGVtZW50IHByaW1pdGl2ZS1zcGVjaWZpYyBsb2dpYyBieSBvdmVycmlkaW5nIGB3cml0ZVByaW1pdGl2ZUJvdW5kc2BcbiAqIGFuZCByZWxhdGVkIGludGVybmFsIG1ldGhvZHMuXG4gKi9cbmV4cG9ydCBjbGFzcyBCVkgge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0dGhpcy5fcm9vdHMgPSBudWxsO1xuXHRcdHRoaXMucHJpbWl0aXZlQnVmZmVyID0gbnVsbDtcblx0XHR0aGlzLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZSA9IG51bGw7XG5cblx0fVxuXG5cdGluaXQoIG9wdGlvbnMgKSB7XG5cblx0XHRvcHRpb25zID0ge1xuXHRcdFx0Li4uREVGQVVMVF9PUFRJT05TLFxuXHRcdFx0Li4ub3B0aW9ucyxcblx0XHR9O1xuXG5cdFx0aWYgKCAnbWF4TGVhZlNpemUnIGluIG9wdGlvbnMgKSB7XG5cblx0XHRcdGNvbnNvbGUud2FybiggJ0JWSDogXCJtYXhMZWFmU2l6ZVwiIG9wdGlvbiBoYXMgYmVlbiBkZXByZWNhdGVkLiBVc2UgXCJ0YXJnZXRMZWFmU2l6ZVwiLCBpbnN0ZWFkLicgKTtcblx0XHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0XHRcdHRhcmdldExlYWZTaXplOiBvcHRpb25zLm1heExlYWZTaXplLFxuXHRcdFx0fTtcblxuXHRcdH1cblxuXHRcdGJ1aWxkUGFja2VkVHJlZSggdGhpcywgb3B0aW9ucyApO1xuXG5cdH1cblxuXHRnZXRSb290UmFuZ2VzKCAvKiByYW5nZSAqLyApIHtcblxuXHRcdC8vIFRPRE86IGNhbiB3ZSBhdm9pZCBwYXNzaW5nIHJhbmdlIGluIGhlcmU/XG5cdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBnZXRSb290UmFuZ2VzKCkgbm90IGltcGxlbWVudGVkJyApO1xuXG5cdH1cblxuXHQvLyB3cml0ZSB0aGUgaS10aCBwcmltaXRpdmUgYm91bmRzIGluIGEgNi12YWx1ZSBtaW4gLyBtYXggZm9ybWF0IHRvIHRoZSBidWZmZXJcblx0Ly8gc3RhcnRpbmcgYXQgdGhlIGdpdmVuIFwid3JpdGVPZmZzZXRcIlxuXHR3cml0ZVByaW1pdGl2ZUJvdW5kcyggLyogaSwgYnVmZmVyLCB3cml0ZU9mZnNldCAqLyApIHtcblxuXHRcdHRocm93IG5ldyBFcnJvciggJ0JWSDogd3JpdGVQcmltaXRpdmVCb3VuZHMoKSBub3QgaW1wbGVtZW50ZWQnICk7XG5cblx0fVxuXG5cdC8vIHdyaXRlcyB0aGUgdW5pb24gYm91bmRzIG9mIGFsbCBwcmltaXRpdmVzIGluIHRoZSBnaXZlbiByYW5nZSBpbiBhIG1pbiAvIG1heCBmb3JtYXRcblx0Ly8gdG8gdGhlIGJ1ZmZlclxuXHR3cml0ZVByaW1pdGl2ZVJhbmdlQm91bmRzKCBvZmZzZXQsIGNvdW50LCB0YXJnZXRCdWZmZXIsIGJhc2VJbmRleCApIHtcblxuXHRcdC8vIEluaXRpYWxpemUgYm91bmRzXG5cdFx0bGV0IG1pblggPSBJbmZpbml0eTtcblx0XHRsZXQgbWluWSA9IEluZmluaXR5O1xuXHRcdGxldCBtaW5aID0gSW5maW5pdHk7XG5cdFx0bGV0IG1heFggPSAtIEluZmluaXR5O1xuXHRcdGxldCBtYXhZID0gLSBJbmZpbml0eTtcblx0XHRsZXQgbWF4WiA9IC0gSW5maW5pdHk7XG5cblx0XHQvLyBjb21wdXRlIHVuaW9uIG9mIGFsbCBib3VuZHNcblx0XHRmb3IgKCBsZXQgaSA9IG9mZnNldCwgZW5kID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBlbmQ7IGkgKysgKSB7XG5cblx0XHRcdHRoaXMud3JpdGVQcmltaXRpdmVCb3VuZHMoIGksIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdC8vIGNvbXB1dGUgdW5pb25cblx0XHRcdGNvbnN0IFsgbHgsIGx5LCBseiwgcngsIHJ5LCByeiBdID0gX3RlbXBCdWZmZXI7XG5cdFx0XHRpZiAoIGx4IDwgbWluWCApIG1pblggPSBseDtcblx0XHRcdGlmICggcnggPiBtYXhYICkgbWF4WCA9IHJ4O1xuXHRcdFx0aWYgKCBseSA8IG1pblkgKSBtaW5ZID0gbHk7XG5cdFx0XHRpZiAoIHJ5ID4gbWF4WSApIG1heFkgPSByeTtcblx0XHRcdGlmICggbHogPCBtaW5aICkgbWluWiA9IGx6O1xuXHRcdFx0aWYgKCByeiA+IG1heFogKSBtYXhaID0gcno7XG5cblx0XHR9XG5cblx0XHQvLyB3cml0ZSBib3VuZHNcblx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDAgXSA9IG1pblg7XG5cdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyAxIF0gPSBtaW5ZO1xuXHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgMiBdID0gbWluWjtcblx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDMgXSA9IG1heFg7XG5cdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyA0IF0gPSBtYXhZO1xuXHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgNSBdID0gbWF4WjtcblxuXHRcdHJldHVybiB0YXJnZXRCdWZmZXI7XG5cblx0fVxuXG5cdGNvbXB1dGVQcmltaXRpdmVCb3VuZHMoIG9mZnNldCwgY291bnQsIHRhcmdldEJ1ZmZlciApIHtcblxuXHRcdGNvbnN0IGJvdW5kc09mZnNldCA9IHRhcmdldEJ1ZmZlci5vZmZzZXQgfHwgMDtcblx0XHRmb3IgKCBsZXQgaSA9IG9mZnNldCwgZW5kID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBlbmQ7IGkgKysgKSB7XG5cblx0XHRcdHRoaXMud3JpdGVQcmltaXRpdmVCb3VuZHMoIGksIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdC8vIGNvbnN0cnVjdGlvbiBwcmltaXRpdmUgYm91bmRzIHJlcXVpcmVzIGEgY2VudGVyICsgaGFsZiBleHRlbnRzIGZvcm1hdFxuXHRcdFx0Y29uc3QgWyBseCwgbHksIGx6LCByeCwgcnksIHJ6IF0gPSBfdGVtcEJ1ZmZlcjtcblxuXHRcdFx0Y29uc3QgY3ggPSAoIGx4ICsgcnggKSAvIDI7XG5cdFx0XHRjb25zdCBjeSA9ICggbHkgKyByeSApIC8gMjtcblx0XHRcdGNvbnN0IGN6ID0gKCBseiArIHJ6ICkgLyAyO1xuXG5cdFx0XHRjb25zdCBoeCA9ICggcnggLSBseCApIC8gMjtcblx0XHRcdGNvbnN0IGh5ID0gKCByeSAtIGx5ICkgLyAyO1xuXHRcdFx0Y29uc3QgaHogPSAoIHJ6IC0gbHogKSAvIDI7XG5cblx0XHRcdGNvbnN0IGJhc2VJbmRleCA9ICggaSAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgMCBdID0gY3g7XG5cdFx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDEgXSA9IGh4ICsgKCBNYXRoLmFicyggY3ggKSArIGh4ICkgKiBGTE9BVDMyX0VQU0lMT047XG5cdFx0XHR0YXJnZXRCdWZmZXJbIGJhc2VJbmRleCArIDIgXSA9IGN5O1xuXHRcdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyAzIF0gPSBoeSArICggTWF0aC5hYnMoIGN5ICkgKyBoeSApICogRkxPQVQzMl9FUFNJTE9OO1xuXHRcdFx0dGFyZ2V0QnVmZmVyWyBiYXNlSW5kZXggKyA0IF0gPSBjejtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgNSBdID0gaHogKyAoIE1hdGguYWJzKCBjeiApICsgaHogKSAqIEZMT0FUMzJfRVBTSUxPTjtcblxuXHRcdH1cblxuXHRcdHJldHVybiB0YXJnZXRCdWZmZXI7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBBZGp1c3RzIGFsbCBwcmltaXRpdmUgb2Zmc2V0cyBzdG9yZWQgaW4gdGhlIEJWSCBsZWFmIG5vZGVzIGJ5IHRoZSBnaXZlbiB2YWx1ZS4gVXNlZnVsIHdoZW5cblx0ICogZ2VvbWV0cnkgYnVmZmVycyBoYXZlIGJlZW4gc2hpZnRlZCBvciBjb21wYWN0ZWQgKGUuZy4gd2hlbiBtZXJnaW5nIGdlb21ldHJpZXMpLlxuXHQgKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG5cdCAqL1xuXHRzaGlmdFByaW1pdGl2ZU9mZnNldHMoIG9mZnNldCApIHtcblxuXHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gdGhpcy5faW5kaXJlY3RCdWZmZXI7XG5cdFx0aWYgKCBpbmRpcmVjdEJ1ZmZlciApIHtcblxuXHRcdFx0Ly8gdGhlIG9mZnNldHMgYXJlIGVtYmVkZGVkIGluIHRoZSBpbmRpcmVjdCBidWZmZXJcblx0XHRcdGZvciAoIGxldCBpID0gMCwgbCA9IGluZGlyZWN0QnVmZmVyLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0aW5kaXJlY3RCdWZmZXJbIGkgXSArPSBvZmZzZXQ7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdC8vIG9mZnNldHMgYXJlIGVtYmVkZGVkIGluIHRoZSBsZWFmIG5vZGVzXG5cdFx0XHRjb25zdCByb290cyA9IHRoaXMuX3Jvb3RzO1xuXHRcdFx0Zm9yICggbGV0IHJvb3RJbmRleCA9IDA7IHJvb3RJbmRleCA8IHJvb3RzLmxlbmd0aDsgcm9vdEluZGV4ICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IHJvb3QgPSByb290c1sgcm9vdEluZGV4IF07XG5cdFx0XHRcdGNvbnN0IHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCByb290ICk7XG5cdFx0XHRcdGNvbnN0IHVpbnQxNkFycmF5ID0gbmV3IFVpbnQxNkFycmF5KCByb290ICk7XG5cdFx0XHRcdGNvbnN0IHRvdGFsTm9kZXMgPSByb290LmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0Zm9yICggbGV0IG5vZGUgPSAwOyBub2RlIDwgdG90YWxOb2Rlczsgbm9kZSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG5vZGUzMkluZGV4ID0gVUlOVDMyX1BFUl9OT0RFICogbm9kZTtcblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IDIgKiBub2RlMzJJbmRleDtcblx0XHRcdFx0XHRpZiAoIElTX0xFQUYoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdFx0XHQvLyBvZmZzZXQgdmFsdWVcblx0XHRcdFx0XHRcdHVpbnQzMkFycmF5WyBub2RlMzJJbmRleCArIDYgXSArPSBvZmZzZXQ7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBUcmF2ZXJzZXMgYWxsIG5vZGVzIG9mIHRoZSBCVkgsIGludm9raW5nIGEgY2FsbGJhY2sgZm9yIGVhY2ggbm9kZS5cblx0ICpcblx0ICogRm9yIGxlYWYgbm9kZXMgdGhlIGNhbGxiYWNrIHJlY2VpdmVzIGAoIGRlcHRoLCBpc0xlYWYsIGJvdW5kaW5nRGF0YSwgb2Zmc2V0LCBjb3VudCApYC5cblx0ICogRm9yIGludGVybmFsIG5vZGVzIGl0IHJlY2VpdmVzIGAoIGRlcHRoLCBpc0xlYWYsIGJvdW5kaW5nRGF0YSwgc3BsaXRBeGlzIClgIGFuZCBtYXlcblx0ICogcmV0dXJuIGB0cnVlYCB0byBzdG9wIGRlc2NlbmRpbmcgaW50byB0aGF0IG5vZGUncyBjaGlsZHJlbi5cblx0ICpcblx0ICogQHBhcmFtIHtGdW5jdGlvbn0gY2FsbGJhY2tcblx0ICogQHBhcmFtIHtudW1iZXJ9IFtyb290SW5kZXg9MF1cblx0ICovXG5cdHRyYXZlcnNlKCBjYWxsYmFjaywgcm9vdEluZGV4ID0gMCApIHtcblxuXHRcdEJWSFRyYXZlcnNhbEhlbHBlci5zZXRCVkgoIHRoaXMsIHJvb3RJbmRleCApO1xuXHRcdEJWSFRyYXZlcnNhbEhlbHBlci50cmF2ZXJzZSggY2FsbGJhY2sgKTtcblx0XHRCVkhUcmF2ZXJzYWxIZWxwZXIucmVzZXQoKTtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJlZml0cyBhbGwgQlZIIG5vZGUgYm91bmRzIHRvIHJlZmxlY3QgdGhlIGN1cnJlbnQgcHJpbWl0aXZlIHBvc2l0aW9ucy4gRmFzdGVyIHRoYW5cblx0ICogcmVidWlsZGluZyB0aGUgQlZIIGJ1dCBwcm9kdWNlcyBhIGxlc3Mgb3B0aW1hbCB0cmVlIGFmdGVyIGxhcmdlIHZlcnRleCBkZWZvcm1hdGlvbnMuXG5cdCAqL1xuXHRyZWZpdCggLyogbm9kZUluZGljZXMgPSBudWxsICovICkge1xuXG5cdFx0Ly8gVE9ETzogYWRkIHN1cHBvcnQgZm9yIFwibm9kZUluZGljZXNcIlxuXHRcdC8vIGlmICggbm9kZUluZGljZXMgJiYgQXJyYXkuaXNBcnJheSggbm9kZUluZGljZXMgKSApIHtcblxuXHRcdC8vIFx0bm9kZUluZGljZXMgPSBuZXcgU2V0KCBub2RlSW5kaWNlcyApO1xuXG5cdFx0Ly8gfVxuXG5cdFx0Y29uc3Qgcm9vdHMgPSB0aGlzLl9yb290cztcblx0XHRmb3IgKCBsZXQgcm9vdEluZGV4ID0gMCwgcm9vdENvdW50ID0gcm9vdHMubGVuZ3RoOyByb290SW5kZXggPCByb290Q291bnQ7IHJvb3RJbmRleCArKyApIHtcblxuXHRcdFx0Y29uc3QgYnVmZmVyID0gcm9vdHNbIHJvb3RJbmRleCBdO1xuXHRcdFx0Y29uc3QgdWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0Y29uc3QgdWludDE2QXJyYXkgPSBuZXcgVWludDE2QXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0Y29uc3QgZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cdFx0XHRjb25zdCB0b3RhbE5vZGVzID0gYnVmZmVyLmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblxuXHRcdFx0Ly8gVHJhdmVyc2Ugbm9kZXMgZnJvbSByaWdodCB0byBsZWZ0IHNvIGNoaWxkcmVuIGFyZSB1cGRhdGVkIGJlZm9yZSBwYXJlbnRzXG5cdFx0XHRmb3IgKCBsZXQgbm9kZUluZGV4ID0gdG90YWxOb2RlcyAtIDE7IG5vZGVJbmRleCA+PSAwOyBub2RlSW5kZXggLS0gKSB7XG5cblx0XHRcdFx0Y29uc3Qgbm9kZUluZGV4MzIgPSBub2RlSW5kZXggKiBVSU5UMzJfUEVSX05PREU7XG5cdFx0XHRcdGNvbnN0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXHRcdFx0XHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdFx0XHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdFx0XHRcdC8vIGdldCB0aGUgYm91bmRzXG5cdFx0XHRcdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0XHRcdFx0XHR0aGlzLndyaXRlUHJpbWl0aXZlUmFuZ2VCb3VuZHMoIG9mZnNldCwgY291bnQsIF90ZW1wQnVmZmVyLCAwICk7XG5cblx0XHRcdFx0XHQvLyB3cml0ZSBkaXJlY3RseSB0byBub2RlIGJvdW5kcyAoYWxyZWFkeSBpbiBtaW4vbWF4IGZvcm1hdClcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXkuc2V0KCBfdGVtcEJ1ZmZlciwgbm9kZUluZGV4MzIgKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdCA9IExFRlRfTk9ERSggbm9kZUluZGV4MzIgKTtcblx0XHRcdFx0XHRjb25zdCByaWdodCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXG5cdFx0XHRcdFx0Ly8gVW5pb24gdGhlIGJvdW5kcyBvZiBsZWZ0IGFuZCByaWdodCBjaGlsZHJlblxuXHRcdFx0XHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdGNvbnN0IGxlZnRNaW4gPSBmbG9hdDMyQXJyYXlbIGxlZnQgKyBpIF07XG5cdFx0XHRcdFx0XHRjb25zdCBsZWZ0TWF4ID0gZmxvYXQzMkFycmF5WyBsZWZ0ICsgaSArIDMgXTtcblx0XHRcdFx0XHRcdGNvbnN0IHJpZ2h0TWluID0gZmxvYXQzMkFycmF5WyByaWdodCArIGkgXTtcblx0XHRcdFx0XHRcdGNvbnN0IHJpZ2h0TWF4ID0gZmxvYXQzMkFycmF5WyByaWdodCArIGkgKyAzIF07XG5cblx0XHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBsZWZ0TWluIDwgcmlnaHRNaW4gPyBsZWZ0TWluIDogcmlnaHRNaW47XG5cdFx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IGxlZnRNYXggPiByaWdodE1heCA/IGxlZnRNYXggOiByaWdodE1heDtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0LyoqXG5cdCAqIENvbXB1dGVzIHRoZSBheGlzLWFsaWduZWQgYm91bmRpbmcgYm94IG9mIGFsbCBwcmltaXRpdmVzIGluIHRoZSBCVkguXG5cdCAqIEBwYXJhbSB7Qm94M30gdGFyZ2V0IC0gVGFyZ2V0IGJveCB0byB3cml0ZSB0aGUgcmVzdWx0IGludG8uXG5cdCAqIEByZXR1cm5zIHtCb3gzfVxuXHQgKi9cblx0Z2V0Qm91bmRpbmdCb3goIHRhcmdldCApIHtcblxuXHRcdHRhcmdldC5tYWtlRW1wdHkoKTtcblxuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0cm9vdHMuZm9yRWFjaCggYnVmZmVyID0+IHtcblxuXHRcdFx0YXJyYXlUb0JveCggMCwgbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICksIF90ZW1wQm94ICk7XG5cdFx0XHR0YXJnZXQudW5pb24oIF90ZW1wQm94ICk7XG5cblx0XHR9ICk7XG5cblx0XHRyZXR1cm4gdGFyZ2V0O1xuXG5cdH1cblxuXHQvKipcblx0ICogQSBnZW5lcmFsaXplZCB0cmF2ZXJzYWwgZnVuY3Rpb24gZm9yIHBlcmZvcm1pbmcgc3BhdGlhbCBxdWVyaWVzIGFnYWluc3QgdGhlIEJWSC4gUmV0dXJuc1xuXHQgKiBgdHJ1ZWAgYXMgc29vbiBhcyBhIHByaW1pdGl2ZSBoYXMgYmVlbiByZXBvcnRlZCBhcyBpbnRlcnNlY3RlZC4gVGhlIHRyZWUgaXMgdHJhdmVyc2VkXG5cdCAqIGRlcHRoLWZpcnN0OyBgYm91bmRzVHJhdmVyc2VPcmRlcmAgY29udHJvbHMgd2hpY2ggY2hpbGQgaXMgdmlzaXRlZCBmaXJzdC4gUmV0dXJuaW5nXG5cdCAqIGBDT05UQUlORURgIGZyb20gYGludGVyc2VjdHNCb3VuZHNgIHNraXBzIGZ1cnRoZXIgY2hpbGQgdHJhdmVyc2FsIGFuZCBpbnRlcnNlY3RzIGFsbFxuXHQgKiBwcmltaXRpdmVzIGluIHRoYXQgc3VidHJlZSBpbW1lZGlhdGVseS5cblx0ICpcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNCb3VuZHNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNCb3VuZHNcblx0ICogQHBhcmFtIHtJbnRlcnNlY3RzUmFuZ2VDYWxsYmFja30gW2NhbGxiYWNrcy5pbnRlcnNlY3RzUmFuZ2VdXG5cdCAqIEBwYXJhbSB7Qm91bmRzVHJhdmVyc2VPcmRlckNhbGxiYWNrfSBbY2FsbGJhY2tzLmJvdW5kc1RyYXZlcnNlT3JkZXJdXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0Ly8gVE9ETzogc2VlIGlmIHdlIGNhbiBnZXQgcmlkIG9mIFwiaXRlcmF0ZUZ1bmNcIiBoZXJlIGFzIHdlbGwgYXMgdGhlIHByaW1pdGl2ZSBzbyB0aGUgZnVuY3Rpb25cblx0Ly8gQVBJIGFsaWducyB3aXRoIHRoZSBcInNoYXBlY2FzdFwiIGltcGxlbWVudGF0aW9uXG5cdHNoYXBlY2FzdCggY2FsbGJhY2tzICkge1xuXG5cdFx0Ly8gVE9ETzogY2FuIHdlIGdldCByaWQgb2YgXCJzY3JhdGNoUHJpbWl0aXZlXCIgYW5kIC8gb3IgXCJpdGVyYXRlXCI/IE9yIG1lcmdlIHRoZW0gc29tZWhvd1xuXHRcdGxldCB7XG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyLFxuXHRcdFx0aW50ZXJzZWN0c0JvdW5kcyxcblx0XHRcdGludGVyc2VjdHNSYW5nZSxcblx0XHRcdGludGVyc2VjdHNQcmltaXRpdmUsXG5cdFx0XHRzY3JhdGNoUHJpbWl0aXZlLFxuXHRcdFx0aXRlcmF0ZSxcblx0XHR9ID0gY2FsbGJhY2tzO1xuXG5cdFx0Ly8gd3JhcCB0aGUgaW50ZXJzZWN0c1JhbmdlIGZ1bmN0aW9uXG5cdFx0aWYgKCBpbnRlcnNlY3RzUmFuZ2UgJiYgaW50ZXJzZWN0c1ByaW1pdGl2ZSApIHtcblxuXHRcdFx0Y29uc3Qgb3JpZ2luYWxJbnRlcnNlY3RzUmFuZ2UgPSBpbnRlcnNlY3RzUmFuZ2U7XG5cdFx0XHRpbnRlcnNlY3RzUmFuZ2UgPSAoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCwgZGVwdGgsIG5vZGVJbmRleCApID0+IHtcblxuXHRcdFx0XHRpZiAoICEgb3JpZ2luYWxJbnRlcnNlY3RzUmFuZ2UoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCwgZGVwdGgsIG5vZGVJbmRleCApICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGl0ZXJhdGUoIG9mZnNldCwgY291bnQsIHRoaXMsIGludGVyc2VjdHNQcmltaXRpdmUsIGNvbnRhaW5lZCwgZGVwdGgsIHNjcmF0Y2hQcmltaXRpdmUgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH07XG5cblx0XHR9IGVsc2UgaWYgKCAhIGludGVyc2VjdHNSYW5nZSApIHtcblxuXHRcdFx0aWYgKCBpbnRlcnNlY3RzUHJpbWl0aXZlICkge1xuXG5cdFx0XHRcdGludGVyc2VjdHNSYW5nZSA9ICggb2Zmc2V0LCBjb3VudCwgY29udGFpbmVkLCBkZXB0aCApID0+IHtcblxuXHRcdFx0XHRcdHJldHVybiBpdGVyYXRlKCBvZmZzZXQsIGNvdW50LCB0aGlzLCBpbnRlcnNlY3RzUHJpbWl0aXZlLCBjb250YWluZWQsIGRlcHRoLCBzY3JhdGNoUHJpbWl0aXZlICk7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2UgPSAoIG9mZnNldCwgY291bnQsIGNvbnRhaW5lZCApID0+IHtcblxuXHRcdFx0XHRcdHJldHVybiBjb250YWluZWQ7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gcnVuIHNoYXBlY2FzdFxuXHRcdGxldCByZXN1bHQgPSBmYWxzZTtcblx0XHRsZXQgbm9kZU9mZnNldCA9IDA7XG5cdFx0Y29uc3Qgcm9vdHMgPSB0aGlzLl9yb290cztcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSByb290cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCByb290ID0gcm9vdHNbIGkgXTtcblx0XHRcdHJlc3VsdCA9IHNoYXBlY2FzdEZ1bmMoIHRoaXMsIGksIGludGVyc2VjdHNCb3VuZHMsIGludGVyc2VjdHNSYW5nZSwgYm91bmRzVHJhdmVyc2VPcmRlciwgbm9kZU9mZnNldCApO1xuXG5cdFx0XHRpZiAoIHJlc3VsdCApIHtcblxuXHRcdFx0XHRicmVhaztcblxuXHRcdFx0fVxuXG5cdFx0XHRub2RlT2Zmc2V0ICs9IHJvb3QuYnl0ZUxlbmd0aCAvIEJZVEVTX1BFUl9OT0RFO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFNpbXVsdGFuZW91c2x5IHRyYXZlcnNlcyB0d28gQlZIIHN0cnVjdHVyZXMgdG8gZmluZCBpbnRlcnNlY3RpbmcgcHJpbWl0aXZlIHBhaXJzLiBSZXR1cm5zXG5cdCAqIGB0cnVlYCBhcyBzb29uIGFzIGFueSBpbnRlcnNlY3Rpb24gaXMgcmVwb3J0ZWQuIEJvdGggdHJlZXMgYXJlIHRyYXZlcnNlZCBkZXB0aC1maXJzdCB3aXRoXG5cdCAqIGFsdGVybmF0aW5nIGRlc2NlbnQuIGBtYXRyaXhUb0xvY2FsYCB0cmFuc2Zvcm1zIGBvdGhlckJ2aGAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqXG5cdCAqIEBwYXJhbSB7QlZIfSBvdGhlckJ2aFxuXHQgKiBAcGFyYW0ge01hdHJpeDR9IG1hdHJpeFRvTG9jYWxcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNSYW5nZXNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNSYW5nZXNcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRidmhjYXN0KCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgY2FsbGJhY2tzICkge1xuXG5cdFx0bGV0IHsgaW50ZXJzZWN0c1JhbmdlcyB9ID0gY2FsbGJhY2tzO1xuXHRcdHJldHVybiBidmhjYXN0KCB0aGlzLCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgaW50ZXJzZWN0c1JhbmdlcyApO1xuXG5cblx0fVxuXG59XG4iLCAiLy8gU3BsaXQgc3RyYXRlZ3kgY29uc3RhbnRzXG5cbi8qKlxuICogT3B0aW9uIGZvciBzcGxpdHRpbmcgZWFjaCBCVkggbm9kZSBkb3duIHRoZSBjZW50ZXIgb2YgdGhlIGxvbmdlc3QgYXhpcyBvZiB0aGUgYm91bmRzLlxuICpcbiAqIFRoaXMgaXMgdGhlIGZhc3Rlc3QgY29uc3RydWN0aW9uIG9wdGlvbiBhbmQgd2lsbCB5aWVsZCBhIGdvb2QsIHBlcmZvcm1hbnQgYm91bmRzLlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IENFTlRFUiA9IDA7XG5cbi8qKlxuICogT3B0aW9uIGZvciBzcGxpdHRpbmcgZWFjaCBCVkggbm9kZSBhdCB0aGUgYXZlcmFnZSBwb2ludCBhbG9uZyB0aGUgbG9uZ2VzdCBheGlzIGZvclxuICogYWxsIHRyaWFuZ2xlIGNlbnRyb2lkcyBpbiB0aGUgYm91bmRzLlxuICpcbiAqIFRoaXMgc3RyYXRlZ3kgbWF5IGJlIGJldHRlciB0aGFuIGBDRU5URVJgIHdpdGggc29tZSBnZW9tZXRyeS5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBBVkVSQUdFID0gMTtcblxuLyoqXG4gKiBPcHRpb24gdG8gdXNlIGEgU3VyZmFjZSBBcmVhIEhldXJpc3RpYyB0byBzcGxpdCB0aGUgYm91bmRzIG1vcmUgb3B0aW1hbGx5LiBUaGlzIFNBSFxuICogaW1wbGVtZW50YXRpb24gdGVzdHMgOCBkaXNjcmV0ZSBzcGxpdHMgaW4gZWFjaCBub2RlIGFsb25nIGVhY2ggYXhpcyB0byBkZXRlcm1pbmVcbiAqIHdoaWNoIHNwbGl0IGlzIHRoZSBsb3dlc3QgY29zdCwgb3IgZXZlcnkgcHJpbWl0aXZlIGNlbnRlciBpbiBzbWFsbCBub2Rlcy5cbiAqXG4gKiBUaGlzIGlzIHRoZSBzbG93ZXN0IGNvbnN0cnVjdGlvbiBvcHRpb24gYnV0IHdpbGwgeWllbGQgdGhlIGJlc3QgYm91bmRzIG9mIHRoZSB0aHJlZVxuICogb3B0aW9ucyBhbmQgdXNlIHRoZSBsZWFzdCBtZW1vcnkuXG4gKiBAdHlwZSB7bnVtYmVyfVxuICovXG5leHBvcnQgY29uc3QgU0FIID0gMjtcblxuLy8gVHJhdmVyc2FsIGNvbnN0YW50c1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgZGlkIG5vdCBpbnRlcnNlY3QgdGhlIGdpdmVuIGJvdW5kaW5nIGJveC5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBOT1RfSU5URVJTRUNURUQgPSAwO1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgZGlkIGludGVyc2VjdCB0aGUgZ2l2ZW4gYm91bmRpbmcgYm94LlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IElOVEVSU0VDVEVEID0gMTtcblxuLyoqXG4gKiBJbmRpY2F0ZSB0aGUgc2hhcGUgZW50aXJlbHkgY29udGFpbnMgdGhlIGdpdmVuIGJvdW5kaW5nIGJveC5cbiAqIEB0eXBlIHtudW1iZXJ9XG4gKi9cbmV4cG9ydCBjb25zdCBDT05UQUlORUQgPSAyO1xuXG4vKipcbiAqIEluZGljYXRlcyB0aGUgc2hhcGUgaW50ZXJzZWN0ZWQgdGhlIGdpdmVuIHJhbmdlIGFuZCB0aGUgdHJhdmVyc2FsIHNob3VsZCBzdG9wLlxuICogQHR5cGUge251bWJlcn1cbiAqL1xuZXhwb3J0IGNvbnN0IFNUT1BfVFJBVkVSU0FMID0gMztcblxuLy8gU0FIIGNvc3QgY29uc3RhbnRzXG4vLyBUT0RPOiBob25lIHRoZXNlIGNvc3RzIG1vcmUuIFRoZSByZWxhdGl2ZSBkaWZmZXJlbmNlIGJldHdlZW4gdGhlbSBzaG91bGQgYmUgdGhlXG4vLyBkaWZmZXJlbmNlIGluIG1lYXN1cmVkIHRpbWUgdG8gcGVyZm9ybSBhIHByaW1pdGl2ZSBpbnRlcnNlY3Rpb24gdnMgdHJhdmVyc2luZ1xuLy8gYm91bmRzLlxuLy8gVE9ETzogY291bGQgYmUgdHVuZWQgcGVyIHByaW1pdGl2ZSB0eXBlICh0cmlhbmdsZXMgdnMgbGluZXMgdnMgcG9pbnRzKVxuZXhwb3J0IGNvbnN0IFBSSU1JVElWRV9JTlRFUlNFQ1RfQ09TVCA9IDEuMjU7XG5leHBvcnQgY29uc3QgVFJBVkVSU0FMX0NPU1QgPSAxO1xuXG5cbi8vIEJ1aWxkIGNvbnN0YW50c1xuZXhwb3J0IGNvbnN0IEJZVEVTX1BFUl9OT0RFID0gNiAqIDQgKyA0ICsgNDtcbmV4cG9ydCBjb25zdCBVSU5UMzJfUEVSX05PREUgPSBCWVRFU19QRVJfTk9ERSAvIDQ7XG5leHBvcnQgY29uc3QgSVNfTEVBRk5PREVfRkxBRyA9IDB4RkZGRjtcblxuLy8gQml0IG1hc2tzIGZvciAzMiBiaXQgbm9kZSBkYXRhXG5leHBvcnQgY29uc3QgTEVBRk5PREVfTUFTS18zMiA9IElTX0xFQUZOT0RFX0ZMQUcgPDwgMTY7XG5cbi8vIEVQU0lMT04gZm9yIGNvbXB1dGluZyBmbG9hdGluZyBwb2ludCBlcnJvciBkdXJpbmcgYnVpbGRcbi8vIGh0dHBzOi8vZW4ud2lraXBlZGlhLm9yZy93aWtpL01hY2hpbmVfZXBzaWxvbiNWYWx1ZXNfZm9yX3N0YW5kYXJkX2hhcmR3YXJlX2Zsb2F0aW5nX3BvaW50X2FyaXRobWV0aWNzXG5leHBvcnQgY29uc3QgRkxPQVQzMl9FUFNJTE9OID0gTWF0aC5wb3coIDIsIC0gMjQgKTtcblxuZXhwb3J0IGNvbnN0IFNLSVBfR0VORVJBVElPTiA9IFN5bWJvbCggJ1NLSVBfR0VORVJBVElPTicgKTtcblxuZXhwb3J0IGNvbnN0IERFRkFVTFRfT1BUSU9OUyA9IHtcblx0c3RyYXRlZ3k6IENFTlRFUixcblx0bWF4RGVwdGg6IDQwLFxuXHR0YXJnZXRMZWFmU2l6ZTogMTAsXG5cdHVzZVNoYXJlZEFycmF5QnVmZmVyOiBmYWxzZSxcblx0c2V0Qm91bmRpbmdCb3g6IHRydWUsXG5cdG9uUHJvZ3Jlc3M6IG51bGwsXG5cdGluZGlyZWN0OiBmYWxzZSxcblx0dmVyYm9zZTogdHJ1ZSxcblx0cmFuZ2U6IG51bGwsXG5cdFsgU0tJUF9HRU5FUkFUSU9OIF06IGZhbHNlLFxufTtcblxuIiwgImV4cG9ydCBmdW5jdGlvbiBhcnJheVRvQm94KCBub2RlSW5kZXgzMiwgYXJyYXksIHRhcmdldCApIHtcblxuXHR0YXJnZXQubWluLnggPSBhcnJheVsgbm9kZUluZGV4MzIgXTtcblx0dGFyZ2V0Lm1pbi55ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMSBdO1xuXHR0YXJnZXQubWluLnogPSBhcnJheVsgbm9kZUluZGV4MzIgKyAyIF07XG5cblx0dGFyZ2V0Lm1heC54ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMyBdO1xuXHR0YXJnZXQubWF4LnkgPSBhcnJheVsgbm9kZUluZGV4MzIgKyA0IF07XG5cdHRhcmdldC5tYXgueiA9IGFycmF5WyBub2RlSW5kZXgzMiArIDUgXTtcblxuXHRyZXR1cm4gdGFyZ2V0O1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBtYWtlRW1wdHlCb3VuZHMoIHRhcmdldCApIHtcblxuXHR0YXJnZXRbIDAgXSA9IHRhcmdldFsgMSBdID0gdGFyZ2V0WyAyIF0gPSBJbmZpbml0eTtcblx0dGFyZ2V0WyAzIF0gPSB0YXJnZXRbIDQgXSA9IHRhcmdldFsgNSBdID0gLSBJbmZpbml0eTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0TG9uZ2VzdEVkZ2VJbmRleCggYm91bmRzICkge1xuXG5cdGxldCBzcGxpdERpbUlkeCA9IC0gMTtcblx0bGV0IHNwbGl0RGlzdCA9IC0gSW5maW5pdHk7XG5cblx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdGNvbnN0IGRpc3QgPSBib3VuZHNbIGkgKyAzIF0gLSBib3VuZHNbIGkgXTtcblx0XHRpZiAoIGRpc3QgPiBzcGxpdERpc3QgKSB7XG5cblx0XHRcdHNwbGl0RGlzdCA9IGRpc3Q7XG5cdFx0XHRzcGxpdERpbUlkeCA9IGk7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiBzcGxpdERpbUlkeDtcblxufVxuXG4vLyBleHBhbmRzIHRoZSBnaXZlbiBib3VuZHMgYnkgdGhlIHByb3ZpZGVkIHByaW1pdGl2ZSBib3VuZHNcbmV4cG9ydCBmdW5jdGlvbiBleHBhbmRCeVByaW1pdGl2ZUJvdW5kcyggc3RhcnRJbmRleCwgcHJpbWl0aXZlQm91bmRzLCBib3VuZHMgKSB7XG5cblx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdGNvbnN0IHRDZW50ZXIgPSBwcmltaXRpdmVCb3VuZHNbIHN0YXJ0SW5kZXggKyAyICogZCBdO1xuXHRcdGNvbnN0IHRIYWxmID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgKyAxIF07XG5cblx0XHRjb25zdCB0TWluID0gdENlbnRlciAtIHRIYWxmO1xuXHRcdGNvbnN0IHRNYXggPSB0Q2VudGVyICsgdEhhbGY7XG5cblx0XHRpZiAoIHRNaW4gPCBib3VuZHNbIGQgXSApIHtcblxuXHRcdFx0Ym91bmRzWyBkIF0gPSB0TWluO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCB0TWF4ID4gYm91bmRzWyBkICsgMyBdICkge1xuXG5cdFx0XHRib3VuZHNbIGQgKyAzIF0gPSB0TWF4O1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG4vLyBjb21wdXRlIGJvdW5kcyBzdXJmYWNlIGFyZWFcbmV4cG9ydCBmdW5jdGlvbiBjb21wdXRlU3VyZmFjZUFyZWEoIGJvdW5kcyApIHtcblxuXHRjb25zdCBkMCA9IGJvdW5kc1sgMyBdIC0gYm91bmRzWyAwIF07XG5cdGNvbnN0IGQxID0gYm91bmRzWyA0IF0gLSBib3VuZHNbIDEgXTtcblx0Y29uc3QgZDIgPSBib3VuZHNbIDUgXSAtIGJvdW5kc1sgMiBdO1xuXG5cdHJldHVybiAyICogKCBkMCAqIGQxICsgZDEgKiBkMiArIGQyICogZDAgKTtcblxufVxuIiwgImltcG9ydCB7IElTX0xFQUZOT0RFX0ZMQUcsIFVJTlQzMl9QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmV4cG9ydCBmdW5jdGlvbiBJU19MRUFGKCBuMTYsIHVpbnQxNkFycmF5ICkge1xuXG5cdHJldHVybiB1aW50MTZBcnJheVsgbjE2ICsgMTUgXSA9PT0gSVNfTEVBRk5PREVfRkxBRztcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gT0ZGU0VUKCBuMzIsIHVpbnQzMkFycmF5ICkge1xuXG5cdHJldHVybiB1aW50MzJBcnJheVsgbjMyICsgNiBdO1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBDT1VOVCggbjE2LCB1aW50MTZBcnJheSApIHtcblxuXHRyZXR1cm4gdWludDE2QXJyYXlbIG4xNiArIDE0IF07XG5cbn1cblxuLy8gUmV0dXJucyB0aGUgdWludDMyLWFsaWduZWQgb2Zmc2V0IG9mIHRoZSBsZWZ0IGNoaWxkIG5vZGUgZm9yIHBlcmZvcm1hbmNlXG5leHBvcnQgZnVuY3Rpb24gTEVGVF9OT0RFKCBuMzIgKSB7XG5cblx0cmV0dXJuIG4zMiArIFVJTlQzMl9QRVJfTk9ERTtcblxufVxuXG4vLyBSZXR1cm5zIHRoZSB1aW50MzItYWxpZ25lZCBvZmZzZXQgb2YgdGhlIHJpZ2h0IGNoaWxkIG5vZGUgZm9yIHBlcmZvcm1hbmNlXG5leHBvcnQgZnVuY3Rpb24gUklHSFRfTk9ERSggbjMyLCB1aW50MzJBcnJheSApIHtcblxuXHQvLyBzdG9yZWQgdmFsdWUgaXMgcmVsYXRpdmUgb2Zmc2V0IGZyb20gcGFyZW50LCBjb252ZXJ0IHRvIGFic29sdXRlIHVpbnQzMiBpbmRleFxuXHRjb25zdCByZWxhdGl2ZU9mZnNldCA9IHVpbnQzMkFycmF5WyBuMzIgKyA2IF07XG5cdHJldHVybiBuMzIgKyByZWxhdGl2ZU9mZnNldCAqIFVJTlQzMl9QRVJfTk9ERTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gU1BMSVRfQVhJUyggbjMyLCB1aW50MzJBcnJheSApIHtcblxuXHRyZXR1cm4gdWludDMyQXJyYXlbIG4zMiArIDcgXTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gQk9VTkRJTkdfREFUQV9JTkRFWCggbjMyICkge1xuXG5cdHJldHVybiBuMzI7XG5cbn1cbiIsICIvLyBjb21wdXRlcyB0aGUgdW5pb24gb2YgdGhlIGJvdW5kcyBvZiBhbGwgb2YgdGhlIGdpdmVuIHByaW1pdGl2ZXMgYW5kIHB1dHMgdGhlIHJlc3VsdGluZyBib3ggaW4gXCJ0YXJnZXRcIi5cbi8vIEEgYm91bmRpbmcgYm94IGlzIGNvbXB1dGVkIGZvciB0aGUgY2VudHJvaWRzIG9mIHRoZSBwcmltaXRpdmVzLCBhcyB3ZWxsLCBhbmQgcGxhY2VkIGluIFwiY2VudHJvaWRUYXJnZXRcIi5cbi8vIFRoZXNlIGFyZSBjb21wdXRlZCB0b2dldGhlciB0byBhdm9pZCByZWR1bmRhbnQgYWNjZXNzZXMgdG8gYm91bmRzIGFycmF5LlxuZXhwb3J0IGZ1bmN0aW9uIGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCB0YXJnZXQsIGNlbnRyb2lkVGFyZ2V0ICkge1xuXG5cdGxldCBtaW54ID0gSW5maW5pdHk7XG5cdGxldCBtaW55ID0gSW5maW5pdHk7XG5cdGxldCBtaW56ID0gSW5maW5pdHk7XG5cdGxldCBtYXh4ID0gLSBJbmZpbml0eTtcblx0bGV0IG1heHkgPSAtIEluZmluaXR5O1xuXHRsZXQgbWF4eiA9IC0gSW5maW5pdHk7XG5cblx0bGV0IGNtaW54ID0gSW5maW5pdHk7XG5cdGxldCBjbWlueSA9IEluZmluaXR5O1xuXHRsZXQgY21pbnogPSBJbmZpbml0eTtcblx0bGV0IGNtYXh4ID0gLSBJbmZpbml0eTtcblx0bGV0IGNtYXh5ID0gLSBJbmZpbml0eTtcblx0bGV0IGNtYXh6ID0gLSBJbmZpbml0eTtcblxuXHRjb25zdCBib3VuZHNPZmZzZXQgPSBwcmltaXRpdmVCb3VuZHMub2Zmc2V0IHx8IDA7XG5cdGZvciAoIGxldCBpID0gKCBvZmZzZXQgLSBib3VuZHNPZmZzZXQgKSAqIDYsIGVuZCA9ICggb2Zmc2V0ICsgY291bnQgLSBib3VuZHNPZmZzZXQgKSAqIDY7IGkgPCBlbmQ7IGkgKz0gNiApIHtcblxuXHRcdGNvbnN0IGN4ID0gcHJpbWl0aXZlQm91bmRzWyBpICsgMCBdO1xuXHRcdGNvbnN0IGh4ID0gcHJpbWl0aXZlQm91bmRzWyBpICsgMSBdO1xuXHRcdGNvbnN0IGx4ID0gY3ggLSBoeDtcblx0XHRjb25zdCByeCA9IGN4ICsgaHg7XG5cdFx0aWYgKCBseCA8IG1pbnggKSBtaW54ID0gbHg7XG5cdFx0aWYgKCByeCA+IG1heHggKSBtYXh4ID0gcng7XG5cdFx0aWYgKCBjeCA8IGNtaW54ICkgY21pbnggPSBjeDtcblx0XHRpZiAoIGN4ID4gY21heHggKSBjbWF4eCA9IGN4O1xuXG5cdFx0Y29uc3QgY3kgPSBwcmltaXRpdmVCb3VuZHNbIGkgKyAyIF07XG5cdFx0Y29uc3QgaHkgPSBwcmltaXRpdmVCb3VuZHNbIGkgKyAzIF07XG5cdFx0Y29uc3QgbHkgPSBjeSAtIGh5O1xuXHRcdGNvbnN0IHJ5ID0gY3kgKyBoeTtcblx0XHRpZiAoIGx5IDwgbWlueSApIG1pbnkgPSBseTtcblx0XHRpZiAoIHJ5ID4gbWF4eSApIG1heHkgPSByeTtcblx0XHRpZiAoIGN5IDwgY21pbnkgKSBjbWlueSA9IGN5O1xuXHRcdGlmICggY3kgPiBjbWF4eSApIGNtYXh5ID0gY3k7XG5cblx0XHRjb25zdCBjeiA9IHByaW1pdGl2ZUJvdW5kc1sgaSArIDQgXTtcblx0XHRjb25zdCBoeiA9IHByaW1pdGl2ZUJvdW5kc1sgaSArIDUgXTtcblx0XHRjb25zdCBseiA9IGN6IC0gaHo7XG5cdFx0Y29uc3QgcnogPSBjeiArIGh6O1xuXHRcdGlmICggbHogPCBtaW56ICkgbWlueiA9IGx6O1xuXHRcdGlmICggcnogPiBtYXh6ICkgbWF4eiA9IHJ6O1xuXHRcdGlmICggY3ogPCBjbWlueiApIGNtaW56ID0gY3o7XG5cdFx0aWYgKCBjeiA+IGNtYXh6ICkgY21heHogPSBjejtcblxuXHR9XG5cblx0dGFyZ2V0WyAwIF0gPSBtaW54O1xuXHR0YXJnZXRbIDEgXSA9IG1pbnk7XG5cdHRhcmdldFsgMiBdID0gbWluejtcblxuXHR0YXJnZXRbIDMgXSA9IG1heHg7XG5cdHRhcmdldFsgNCBdID0gbWF4eTtcblx0dGFyZ2V0WyA1IF0gPSBtYXh6O1xuXG5cdGNlbnRyb2lkVGFyZ2V0WyAwIF0gPSBjbWlueDtcblx0Y2VudHJvaWRUYXJnZXRbIDEgXSA9IGNtaW55O1xuXHRjZW50cm9pZFRhcmdldFsgMiBdID0gY21pbno7XG5cblx0Y2VudHJvaWRUYXJnZXRbIDMgXSA9IGNtYXh4O1xuXHRjZW50cm9pZFRhcmdldFsgNCBdID0gY21heHk7XG5cdGNlbnRyb2lkVGFyZ2V0WyA1IF0gPSBjbWF4ejtcblxufVxuIiwgImltcG9ydCB7IGdldExvbmdlc3RFZGdlSW5kZXgsIGNvbXB1dGVTdXJmYWNlQXJlYSwgZXhwYW5kQnlQcmltaXRpdmVCb3VuZHMgfSBmcm9tICcuLi8uLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBDRU5URVIsIEFWRVJBR0UsIFNBSCwgUFJJTUlUSVZFX0lOVEVSU0VDVF9DT1NULCBUUkFWRVJTQUxfQ09TVCB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmNvbnN0IEJJTl9DT1VOVCA9IDg7XG5cbi8vIG5vZGVzIHdpdGggZmV3ZXIgcHJpbWl0aXZlcyB0aGFuIHRoaXMgdGVzdCBhIHNwbGl0IGF0IGV2ZXJ5IHByaW1pdGl2ZSBjZW50ZXIgaW5zdGVhZCBvZiBiaW5uaW5nXG5jb25zdCBTV0VFUF9DT1VOVCA9IDg7XG5cbi8vIHBlciBiaW4gcHJpbWl0aXZlIGNvdW50IGFuZCBib3VuZHMsIGFuZCB0aGUgdW5pb24gb2YgdGhlIGJvdW5kcyBmcm9tIGVhY2ggYmluIHRvIHRoZSBsYXN0XG5jb25zdCBiaW5Db3VudHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEludDMyQXJyYXkoIEJJTl9DT1VOVCApO1xuY29uc3QgYmluQm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIEJJTl9DT1VOVCAqIDYgKTtcbmNvbnN0IGJpblJpZ2h0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIEJJTl9DT1VOVCAqIDYgKTtcbmNvbnN0IGxlZnRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEZsb2F0MzJBcnJheSggNiApO1xuY29uc3QgcmlnaHRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IEZsb2F0MzJBcnJheSggNiApO1xuXG4vLyB0aGUgcHJpbWl0aXZlcyBvZiBhIHNtYWxsIG5vZGUgb3JkZXJlZCBhbG9uZyBhbiBheGlzLCBhbmQgdGhlIGJvdW5kcyBvZiB0aGUgdGFpbCBmcm9tIGVhY2ggcG9zaXRpb25cbmNvbnN0IHN3ZWVwT3JkZXIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEludDMyQXJyYXkoIFNXRUVQX0NPVU5UICk7XG5jb25zdCBzd2VlcFJpZ2h0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIFNXRUVQX0NPVU5UICogNiApO1xuXG4vLyBleHBhbmRzIHRoZSBib3VuZHMgc3RvcmVkIGF0IFwib2Zmc2V0XCIgaW4gXCJib3VuZHNcIiBieSB0aGUgcHJpbWl0aXZlIGF0IFwic3RhcnRJbmRleFwiXG5mdW5jdGlvbiBleHBhbmRCb3VuZHNBdCggc3RhcnRJbmRleCwgcHJpbWl0aXZlQm91bmRzLCBib3VuZHMsIG9mZnNldCApIHtcblxuXHRmb3IgKCBsZXQgZCA9IDA7IGQgPCAzOyBkICsrICkge1xuXG5cdFx0Y29uc3QgY2VudGVyID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgXTtcblx0XHRjb25zdCBoYWxmID0gcHJpbWl0aXZlQm91bmRzWyBzdGFydEluZGV4ICsgMiAqIGQgKyAxIF07XG5cdFx0Y29uc3QgbWluID0gY2VudGVyIC0gaGFsZjtcblx0XHRjb25zdCBtYXggPSBjZW50ZXIgKyBoYWxmO1xuXHRcdGlmICggbWluIDwgYm91bmRzWyBvZmZzZXQgKyBkIF0gKSBib3VuZHNbIG9mZnNldCArIGQgXSA9IG1pbjtcblx0XHRpZiAoIG1heCA+IGJvdW5kc1sgb2Zmc2V0ICsgZCArIDMgXSApIGJvdW5kc1sgb2Zmc2V0ICsgZCArIDMgXSA9IG1heDtcblxuXHR9XG5cbn1cblxuZnVuY3Rpb24gY29tcHV0ZVN1cmZhY2VBcmVhQXQoIGFycmF5LCBvZmZzZXQgKSB7XG5cblx0Y29uc3QgZDAgPSBhcnJheVsgb2Zmc2V0ICsgMyBdIC0gYXJyYXlbIG9mZnNldCBdO1xuXHRjb25zdCBkMSA9IGFycmF5WyBvZmZzZXQgKyA0IF0gLSBhcnJheVsgb2Zmc2V0ICsgMSBdO1xuXHRjb25zdCBkMiA9IGFycmF5WyBvZmZzZXQgKyA1IF0gLSBhcnJheVsgb2Zmc2V0ICsgMiBdO1xuXG5cdHJldHVybiAyICogKCBkMCAqIGQxICsgZDEgKiBkMiArIGQyICogZDAgKTtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0T3B0aW1hbFNwbGl0KCBub2RlQm91bmRpbmdEYXRhLCBjZW50cm9pZEJvdW5kaW5nRGF0YSwgcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBzdHJhdGVneSApIHtcblxuXHRsZXQgYXhpcyA9IC0gMTtcblx0bGV0IHBvcyA9IDA7XG5cblx0Ly8gQ2VudGVyXG5cdGlmICggc3RyYXRlZ3kgPT09IENFTlRFUiApIHtcblxuXHRcdGF4aXMgPSBnZXRMb25nZXN0RWRnZUluZGV4KCBjZW50cm9pZEJvdW5kaW5nRGF0YSApO1xuXHRcdGlmICggYXhpcyAhPT0gLSAxICkge1xuXG5cdFx0XHRwb3MgPSAoIGNlbnRyb2lkQm91bmRpbmdEYXRhWyBheGlzIF0gKyBjZW50cm9pZEJvdW5kaW5nRGF0YVsgYXhpcyArIDMgXSApIC8gMjtcblxuXHRcdH1cblxuXHR9IGVsc2UgaWYgKCBzdHJhdGVneSA9PT0gQVZFUkFHRSApIHtcblxuXHRcdGF4aXMgPSBnZXRMb25nZXN0RWRnZUluZGV4KCBub2RlQm91bmRpbmdEYXRhICk7XG5cdFx0aWYgKCBheGlzICE9PSAtIDEgKSB7XG5cblx0XHRcdHBvcyA9IGdldEF2ZXJhZ2UoIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgYXhpcyApO1xuXG5cdFx0fVxuXG5cdH0gZWxzZSBpZiAoIHN0cmF0ZWd5ID09PSBTQUggKSB7XG5cblx0XHRjb25zdCByb290U3VyZmFjZUFyZWEgPSBjb21wdXRlU3VyZmFjZUFyZWEoIG5vZGVCb3VuZGluZ0RhdGEgKTtcblx0XHRsZXQgYmVzdENvc3QgPSBQUklNSVRJVkVfSU5URVJTRUNUX0NPU1QgKiBjb3VudDtcblxuXHRcdC8vIGl0ZXJhdGUgb3ZlciBhbGwgYXhlc1xuXHRcdGNvbnN0IGJvdW5kc09mZnNldCA9IHByaW1pdGl2ZUJvdW5kcy5vZmZzZXQgfHwgMDtcblx0XHRjb25zdCBjU3RhcnQgPSAoIG9mZnNldCAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRjb25zdCBjRW5kID0gKCBvZmZzZXQgKyBjb3VudCAtIGJvdW5kc09mZnNldCApICogNjtcblx0XHRmb3IgKCBsZXQgYSA9IDA7IGEgPCAzOyBhICsrICkge1xuXG5cdFx0XHRjb25zdCBheGlzTGVmdCA9IGNlbnRyb2lkQm91bmRpbmdEYXRhWyBhIF07XG5cdFx0XHRjb25zdCBheGlzUmlnaHQgPSBjZW50cm9pZEJvdW5kaW5nRGF0YVsgYSArIDMgXTtcblx0XHRcdGNvbnN0IGF4aXNMZW5ndGggPSBheGlzUmlnaHQgLSBheGlzTGVmdDtcblx0XHRcdGNvbnN0IGJpbldpZHRoID0gYXhpc0xlbmd0aCAvIEJJTl9DT1VOVDtcblxuXHRcdFx0Ly8gSWYgd2UgaGF2ZSBmZXdlciBwcmltaXRpdmVzIHRoYW4gd2UncmUgcGxhbm5pbmcgdG8gc3BsaXQgdGhlbiBqdXN0IGNoZWNrIGFsbFxuXHRcdFx0Ly8gdGhlIHByaW1pdGl2ZSBwb3NpdGlvbnMgYmVjYXVzZSBpdCB3aWxsIGJlIGZhc3Rlci5cblx0XHRcdGlmICggY291bnQgPCBTV0VFUF9DT1VOVCApIHtcblxuXHRcdFx0XHQvLyBvcmRlciB0aGUgcHJpbWl0aXZlcyBieSBjZW50ZXIgYWxvbmcgdGhlIGF4aXNcblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQ7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBjID0gY1N0YXJ0ICsgaSAqIDY7XG5cdFx0XHRcdFx0Y29uc3QgY2VudGVyID0gcHJpbWl0aXZlQm91bmRzWyBjICsgMiAqIGEgXTtcblx0XHRcdFx0XHRsZXQgaiA9IGk7XG5cdFx0XHRcdFx0d2hpbGUgKCBqID4gMCAmJiBwcmltaXRpdmVCb3VuZHNbIHN3ZWVwT3JkZXJbIGogLSAxIF0gKyAyICogYSBdID4gY2VudGVyICkge1xuXG5cdFx0XHRcdFx0XHRzd2VlcE9yZGVyWyBqIF0gPSBzd2VlcE9yZGVyWyBqIC0gMSBdO1xuXHRcdFx0XHRcdFx0aiAtLTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHN3ZWVwT3JkZXJbIGogXSA9IGM7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdC8vIHRoZSBib3VuZHMgb2YgdGhlIHByaW1pdGl2ZXMgZnJvbSBlYWNoIHBvc2l0aW9uIHRvIHRoZSBlbmRcblx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgXSA9IEluZmluaXR5O1xuXHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgKyAzIF0gPSAtIEluZmluaXR5O1xuXHRcdFx0XHRcdHJpZ2h0Qm91bmRzWyBkIF0gPSBJbmZpbml0eTtcblx0XHRcdFx0XHRyaWdodEJvdW5kc1sgZCArIDMgXSA9IC0gSW5maW5pdHk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdGZvciAoIGxldCBpID0gY291bnQgLSAxOyBpID49IDA7IGkgLS0gKSB7XG5cblx0XHRcdFx0XHRleHBhbmRCeVByaW1pdGl2ZUJvdW5kcyggc3dlZXBPcmRlclsgaSBdLCBwcmltaXRpdmVCb3VuZHMsIHJpZ2h0Qm91bmRzICk7XG5cdFx0XHRcdFx0c3dlZXBSaWdodEJvdW5kcy5zZXQoIHJpZ2h0Qm91bmRzLCBpICogNiApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHQvLyBzd2VlcCB0aGUgc3BsaXRzIGJldHdlZW4gY29uc2VjdXRpdmUgY2VudGVycywgZ3Jvd2luZyB0aGUgbGVmdCBib3VuZHMgYXMgd2UgZ29cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQgLSAxOyBpICsrICkge1xuXG5cdFx0XHRcdFx0ZXhwYW5kQnlQcmltaXRpdmVCb3VuZHMoIHN3ZWVwT3JkZXJbIGkgXSwgcHJpbWl0aXZlQm91bmRzLCBsZWZ0Qm91bmRzICk7XG5cblx0XHRcdFx0XHQvLyBhIHByaW1pdGl2ZSB3aG9zZSBjZW50ZXIgbGllcyBvbiB0aGUgc3BsaXQgcGxhbmUgaXMgY29uc2lkZXJlZCB0byBiZSBvbiB0aGUgcmlnaHRcblx0XHRcdFx0XHQvLyBzaWRlLCBzbyBlcXVhbCBjZW50ZXJzIGNhbm5vdCBiZSBzcGxpdCBhcGFydFxuXHRcdFx0XHRcdGNvbnN0IGNhbmRpZGF0ZSA9IHByaW1pdGl2ZUJvdW5kc1sgc3dlZXBPcmRlclsgaSArIDEgXSArIDIgKiBhIF07XG5cdFx0XHRcdFx0aWYgKCBwcmltaXRpdmVCb3VuZHNbIHN3ZWVwT3JkZXJbIGkgXSArIDIgKiBhIF0gPT09IGNhbmRpZGF0ZSApIHtcblxuXHRcdFx0XHRcdFx0Y29udGludWU7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHQvLyBjaGVjayB0aGUgY29zdCBvZiB0aGlzIHNwbGl0XG5cdFx0XHRcdFx0Y29uc3QgbGVmdENvdW50ID0gaSArIDE7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHRDb3VudCA9IGNvdW50IC0gbGVmdENvdW50O1xuXHRcdFx0XHRcdGNvbnN0IGxlZnRQcm9iID0gY29tcHV0ZVN1cmZhY2VBcmVhKCBsZWZ0Qm91bmRzICkgLyByb290U3VyZmFjZUFyZWE7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHRQcm9iID0gY29tcHV0ZVN1cmZhY2VBcmVhQXQoIHN3ZWVwUmlnaHRCb3VuZHMsIGxlZnRDb3VudCAqIDYgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblx0XHRcdFx0XHRjb25zdCBjb3N0ID0gVFJBVkVSU0FMX0NPU1QgKyBQUklNSVRJVkVfSU5URVJTRUNUX0NPU1QgKiAoXG5cdFx0XHRcdFx0XHRsZWZ0UHJvYiAqIGxlZnRDb3VudCArIHJpZ2h0UHJvYiAqIHJpZ2h0Q291bnRcblx0XHRcdFx0XHQpO1xuXG5cdFx0XHRcdFx0aWYgKCBjb3N0IDwgYmVzdENvc3QgKSB7XG5cblx0XHRcdFx0XHRcdGF4aXMgPSBhO1xuXHRcdFx0XHRcdFx0YmVzdENvc3QgPSBjb3N0O1xuXHRcdFx0XHRcdFx0cG9zID0gY2FuZGlkYXRlO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHQvLyByZXNldCB0aGUgYmluc1xuXHRcdFx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCBCSU5fQ09VTlQ7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRiaW5Db3VudHNbIGkgXSA9IDA7XG5cdFx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdFx0YmluQm91bmRzWyBpICogNiArIGQgXSA9IEluZmluaXR5O1xuXHRcdFx0XHRcdFx0YmluQm91bmRzWyBpICogNiArIGQgKyAzIF0gPSAtIEluZmluaXR5O1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHQvLyBpdGVyYXRlIG92ZXIgYWxsIGNlbnRlciBwb3NpdGlvbnNcblx0XHRcdFx0Zm9yICggbGV0IGMgPSBjU3RhcnQ7IGMgPCBjRW5kOyBjICs9IDYgKSB7XG5cblx0XHRcdFx0XHRjb25zdCB0cmlDZW50ZXIgPSBwcmltaXRpdmVCb3VuZHNbIGMgKyAyICogYSBdO1xuXHRcdFx0XHRcdGNvbnN0IHJlbGF0aXZlQ2VudGVyID0gdHJpQ2VudGVyIC0gYXhpc0xlZnQ7XG5cblx0XHRcdFx0XHQvLyBpbiB0aGUgcGFydGl0aW9uIGZ1bmN0aW9uIGlmIHRoZSBjZW50cm9pZCBsaWVzIG9uIHRoZSBzcGxpdCBwbGFuZSB0aGVuIGl0IGlzXG5cdFx0XHRcdFx0Ly8gY29uc2lkZXJlZCB0byBiZSBvbiB0aGUgcmlnaHQgc2lkZSBvZiB0aGUgc3BsaXRcblx0XHRcdFx0XHRsZXQgYmluSW5kZXggPSB+IH4gKCByZWxhdGl2ZUNlbnRlciAvIGJpbldpZHRoICk7XG5cdFx0XHRcdFx0aWYgKCBiaW5JbmRleCA+PSBCSU5fQ09VTlQgKSBiaW5JbmRleCA9IEJJTl9DT1VOVCAtIDE7XG5cblx0XHRcdFx0XHRiaW5Db3VudHNbIGJpbkluZGV4IF0gKys7XG5cdFx0XHRcdFx0ZXhwYW5kQm91bmRzQXQoIGMsIHByaW1pdGl2ZUJvdW5kcywgYmluQm91bmRzLCBiaW5JbmRleCAqIDYgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0Ly8gY2FjaGUgdGhlIHVuaW9uZWQgYm91bmRzIGZyb20gcmlnaHQgdG8gbGVmdCBzbyB3ZSBkb24ndCBoYXZlIHRvIHJlZ2VuZXJhdGUgdGhlbSBlYWNoIHRpbWVcblx0XHRcdFx0Y29uc3QgbGFzdCA9ICggQklOX0NPVU5UIC0gMSApICogNjtcblx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgNjsgZCArKyApIHtcblxuXHRcdFx0XHRcdGJpblJpZ2h0Qm91bmRzWyBsYXN0ICsgZCBdID0gYmluQm91bmRzWyBsYXN0ICsgZCBdO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRmb3IgKCBsZXQgaSA9IEJJTl9DT1VOVCAtIDI7IGkgPj0gMDsgaSAtLSApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG8gPSBpICogNjtcblx0XHRcdFx0XHRjb25zdCBuZXh0ID0gbyArIDY7XG5cdFx0XHRcdFx0Zm9yICggbGV0IGQgPSAwOyBkIDwgMzsgZCArKyApIHtcblxuXHRcdFx0XHRcdFx0YmluUmlnaHRCb3VuZHNbIG8gKyBkIF0gPSBNYXRoLm1pbiggYmluQm91bmRzWyBvICsgZCBdLCBiaW5SaWdodEJvdW5kc1sgbmV4dCArIGQgXSApO1xuXHRcdFx0XHRcdFx0YmluUmlnaHRCb3VuZHNbIG8gKyBkICsgMyBdID0gTWF0aC5tYXgoIGJpbkJvdW5kc1sgbyArIGQgKyAzIF0sIGJpblJpZ2h0Qm91bmRzWyBuZXh0ICsgZCArIDMgXSApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRsZXQgbGVmdENvdW50ID0gMDtcblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgQklOX0NPVU5UIC0gMTsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG8gPSBpICogNjtcblx0XHRcdFx0XHRjb25zdCBiaW5Db3VudCA9IGJpbkNvdW50c1sgaSBdO1xuXG5cdFx0XHRcdFx0Ly8gZG9uJ3QgZG8gYW55dGhpbmcgd2l0aCB0aGUgYm91bmRzIGlmIHRoZSBuZXcgYm91bmRzIGhhdmUgbm8gcHJpbWl0aXZlc1xuXHRcdFx0XHRcdGlmICggYmluQ291bnQgIT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdGZvciAoIGxldCBkID0gMDsgZCA8IDM7IGQgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0aWYgKCBsZWZ0Q291bnQgPT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRsZWZ0Qm91bmRzWyBkIF0gPSBiaW5Cb3VuZHNbIG8gKyBkIF07XG5cdFx0XHRcdFx0XHRcdFx0bGVmdEJvdW5kc1sgZCArIDMgXSA9IGJpbkJvdW5kc1sgbyArIGQgKyAzIF07XG5cblx0XHRcdFx0XHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgXSA9IE1hdGgubWluKCBsZWZ0Qm91bmRzWyBkIF0sIGJpbkJvdW5kc1sgbyArIGQgXSApO1xuXHRcdFx0XHRcdFx0XHRcdGxlZnRCb3VuZHNbIGQgKyAzIF0gPSBNYXRoLm1heCggbGVmdEJvdW5kc1sgZCArIDMgXSwgYmluQm91bmRzWyBvICsgZCArIDMgXSApO1xuXG5cdFx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0bGVmdENvdW50ICs9IGJpbkNvdW50O1xuXG5cdFx0XHRcdFx0Ly8gY2hlY2sgdGhlIGNvc3Qgb2YgdGhpcyBzcGxpdFxuXHRcdFx0XHRcdGxldCBsZWZ0UHJvYiA9IDA7XG5cdFx0XHRcdFx0bGV0IHJpZ2h0UHJvYiA9IDA7XG5cblx0XHRcdFx0XHRpZiAoIGxlZnRDb3VudCAhPT0gMCApIHtcblxuXHRcdFx0XHRcdFx0bGVmdFByb2IgPSBjb21wdXRlU3VyZmFjZUFyZWEoIGxlZnRCb3VuZHMgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0Q291bnQgPSBjb3VudCAtIGxlZnRDb3VudDtcblx0XHRcdFx0XHRpZiAoIHJpZ2h0Q291bnQgIT09IDAgKSB7XG5cblx0XHRcdFx0XHRcdHJpZ2h0UHJvYiA9IGNvbXB1dGVTdXJmYWNlQXJlYUF0KCBiaW5SaWdodEJvdW5kcywgbyArIDYgKSAvIHJvb3RTdXJmYWNlQXJlYTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdGNvbnN0IGNvc3QgPSBUUkFWRVJTQUxfQ09TVCArIFBSSU1JVElWRV9JTlRFUlNFQ1RfQ09TVCAqIChcblx0XHRcdFx0XHRcdGxlZnRQcm9iICogbGVmdENvdW50ICsgcmlnaHRQcm9iICogcmlnaHRDb3VudFxuXHRcdFx0XHRcdCk7XG5cblx0XHRcdFx0XHRpZiAoIGNvc3QgPCBiZXN0Q29zdCApIHtcblxuXHRcdFx0XHRcdFx0YXhpcyA9IGE7XG5cdFx0XHRcdFx0XHRiZXN0Q29zdCA9IGNvc3Q7XG5cdFx0XHRcdFx0XHRwb3MgPSBheGlzTGVmdCArIGJpbldpZHRoICsgaSAqIGJpbldpZHRoO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zb2xlLndhcm4oIGBCVkg6IEludmFsaWQgYnVpbGQgc3RyYXRlZ3kgdmFsdWUgJHsgc3RyYXRlZ3kgfSB1c2VkLmAgKTtcblxuXHR9XG5cblx0cmV0dXJuIHsgYXhpcywgcG9zIH07XG5cbn1cblxuLy8gcmV0dXJucyB0aGUgYXZlcmFnZSBjb29yZGluYXRlIG9uIHRoZSBzcGVjaWZpZWQgYXhpcyBvZiBhbGwgdGhlIHByb3ZpZGVkIHByaW1pdGl2ZXNcbmZ1bmN0aW9uIGdldEF2ZXJhZ2UoIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgYXhpcyApIHtcblxuXHRsZXQgYXZnID0gMDtcblx0Y29uc3QgYm91bmRzT2Zmc2V0ID0gcHJpbWl0aXZlQm91bmRzLm9mZnNldDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cdFx0YXZnICs9IHByaW1pdGl2ZUJvdW5kc1sgKCBpIC0gYm91bmRzT2Zmc2V0ICkgKiA2ICsgYXhpcyAqIDIgXTtcblxuXHR9XG5cblx0cmV0dXJuIGF2ZyAvIGNvdW50O1xuXG59XG4iLCAiLy8gcmVvcmRlcnMgdGhlIHBhcnRpdGlvbiBidWZmZXIgc3VjaCB0aGF0IGZvciBgY291bnRgIGVsZW1lbnRzIGFmdGVyIGBvZmZzZXRgLCBlbGVtZW50cyBvbiB0aGUgbGVmdCBzaWRlIG9mIHRoZSBzcGxpdFxuLy8gd2lsbCBiZSBvbiB0aGUgbGVmdCBhbmQgZWxlbWVudHMgb24gdGhlIHJpZ2h0IHNpZGUgb2YgdGhlIHNwbGl0IHdpbGwgYmUgb24gdGhlIHJpZ2h0LiByZXR1cm5zIHRoZSBpbmRleFxuLy8gb2YgdGhlIGZpcnN0IGVsZW1lbnQgb24gdGhlIHJpZ2h0IHNpZGUsIG9yIG9mZnNldCArIGNvdW50IGlmIHRoZXJlIGFyZSBubyBlbGVtZW50cyBvbiB0aGUgcmlnaHQgc2lkZS5cbmV4cG9ydCBmdW5jdGlvbiBwYXJ0aXRpb24oIGJ1ZmZlciwgc3RyaWRlLCBwcmltaXRpdmVCb3VuZHMsIG9mZnNldCwgY291bnQsIHNwbGl0ICkge1xuXG5cdGxldCBsZWZ0ID0gb2Zmc2V0O1xuXHRsZXQgcmlnaHQgPSBvZmZzZXQgKyBjb3VudCAtIDE7XG5cdGNvbnN0IHBvcyA9IHNwbGl0LnBvcztcblx0Y29uc3QgYXhpc09mZnNldCA9IHNwbGl0LmF4aXMgKiAyO1xuXHRjb25zdCBib3VuZHNPZmZzZXQgPSBwcmltaXRpdmVCb3VuZHMub2Zmc2V0IHx8IDA7XG5cblx0Ly8gaG9hcmUgcGFydGl0aW9uaW5nLCBzZWUgZS5nLiBodHRwczovL2VuLndpa2lwZWRpYS5vcmcvd2lraS9RdWlja3NvcnQjSG9hcmVfcGFydGl0aW9uX3NjaGVtZVxuXHR3aGlsZSAoIHRydWUgKSB7XG5cblx0XHR3aGlsZSAoIGxlZnQgPD0gcmlnaHQgJiYgcHJpbWl0aXZlQm91bmRzWyAoIGxlZnQgLSBib3VuZHNPZmZzZXQgKSAqIDYgKyBheGlzT2Zmc2V0IF0gPCBwb3MgKSB7XG5cblx0XHRcdGxlZnQgKys7XG5cblx0XHR9XG5cblx0XHQvLyBpZiBhIHByaW1pdGl2ZSBjZW50ZXIgbGllcyBvbiB0aGUgcGFydGl0aW9uIHBsYW5lIGl0IGlzIGNvbnNpZGVyZWQgdG8gYmUgb24gdGhlIHJpZ2h0IHNpZGVcblx0XHR3aGlsZSAoIGxlZnQgPD0gcmlnaHQgJiYgcHJpbWl0aXZlQm91bmRzWyAoIHJpZ2h0IC0gYm91bmRzT2Zmc2V0ICkgKiA2ICsgYXhpc09mZnNldCBdID49IHBvcyApIHtcblxuXHRcdFx0cmlnaHQgLS07XG5cblx0XHR9XG5cblx0XHRpZiAoIGxlZnQgPCByaWdodCApIHtcblxuXHRcdFx0Ly8gd2UgbmVlZCB0byBzd2FwIGFsbCBvZiB0aGUgaW5mb3JtYXRpb24gYXNzb2NpYXRlZCB3aXRoIHRoZSBwcmltaXRpdmVzIGF0IGluZGV4XG5cdFx0XHQvLyBsZWZ0IGFuZCByaWdodDsgdGhhdCdzIHRoZSBlbGVtZW50cyBpbiB0aGUgcGFydGl0aW9uIGJ1ZmZlciBhbmQgdGhlIGJvdW5kc1xuXHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgc3RyaWRlOyBpICsrICkge1xuXG5cdFx0XHRcdGxldCB0MCA9IGJ1ZmZlclsgbGVmdCAqIHN0cmlkZSArIGkgXTtcblx0XHRcdFx0YnVmZmVyWyBsZWZ0ICogc3RyaWRlICsgaSBdID0gYnVmZmVyWyByaWdodCAqIHN0cmlkZSArIGkgXTtcblx0XHRcdFx0YnVmZmVyWyByaWdodCAqIHN0cmlkZSArIGkgXSA9IHQwO1xuXG5cdFx0XHR9XG5cblx0XHRcdC8vIHN3YXAgYm91bmRzXG5cdFx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCA2OyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGwgPSBsZWZ0IC0gYm91bmRzT2Zmc2V0O1xuXHRcdFx0XHRjb25zdCByID0gcmlnaHQgLSBib3VuZHNPZmZzZXQ7XG5cdFx0XHRcdGNvbnN0IHRiID0gcHJpbWl0aXZlQm91bmRzWyBsICogNiArIGkgXTtcblx0XHRcdFx0cHJpbWl0aXZlQm91bmRzWyBsICogNiArIGkgXSA9IHByaW1pdGl2ZUJvdW5kc1sgciAqIDYgKyBpIF07XG5cdFx0XHRcdHByaW1pdGl2ZUJvdW5kc1sgciAqIDYgKyBpIF0gPSB0YjtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZWZ0ICsrO1xuXHRcdFx0cmlnaHQgLS07XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gbGVmdDtcblxuXHRcdH1cblxuXHR9XG5cbn1cbiIsICJpbXBvcnQgeyBnZXRCb3VuZHMgfSBmcm9tICcuL2NvbXB1dGVCb3VuZHNVdGlscy5qcyc7XG5pbXBvcnQgeyBnZXRPcHRpbWFsU3BsaXQgfSBmcm9tICcuL3NwbGl0VXRpbHMuanMnO1xuaW1wb3J0IHsgZ2V0TG9uZ2VzdEVkZ2VJbmRleCB9IGZyb20gJy4uLy4uL3V0aWxzL0FycmF5Qm94VXRpbGl0aWVzLmpzJztcbmltcG9ydCB7IEJZVEVTX1BFUl9OT0RFLCBVSU5UMzJfUEVSX05PREUsIElTX0xFQUZOT0RFX0ZMQUcgfSBmcm9tICcuLi9Db25zdGFudHMuanMnO1xuaW1wb3J0IHsgcGFydGl0aW9uIH0gZnJvbSAnLi9zb3J0VXRpbHMuanMnO1xuXG5jb25zdCBNQVhfUE9JTlRFUiA9IE1hdGgucG93KCAyLCAzMiApO1xuXG4vLyB0aGUgYm91bmRzIGFuZCBjZW50cm9pZCBib3VuZHMgb2YgdGhlIG5vZGUgYWJvdXQgdG8gYmUgc3BsaXRcbmNvbnN0IF9ub2RlQm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBGbG9hdDMyQXJyYXkoIDYgKTtcbmNvbnN0IF9jZW50cm9pZEJvdW5kcyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgRmxvYXQzMkFycmF5KCA2ICk7XG5cbi8vIEJ1aWxkcyB0aGUgdHJlZSBvdmVyIHRoZSBnaXZlbiBwcmltaXRpdmUgcmFuZ2UgZGlyZWN0bHkgaW50byBhIHBhY2tlZCBub2RlIGJ1ZmZlciBhbmQgcmV0dXJuc1xuLy8gaXQgdHJpbW1lZCB0byB0aGUgbm9kZXMgd3JpdHRlbi4gTm9kZXMgYXJlIHdyaXR0ZW4gZGVwdGggZmlyc3QsIHNvIGEgbGVmdCBjaGlsZCBkaXJlY3RseSBmb2xsb3dzXG4vLyBpdHMgcGFyZW50IGFuZCB0aGUgcmlnaHQgY2hpbGQgaXMgc3RvcmVkIGFzIGEgcmVsYXRpdmUgbm9kZSBvZmZzZXQuXG4vL1xuLy8gcGFjayBzdHJ1Y3R1cmVcbi8vIGJvdW5kaW5nRGF0YSAgXHRcdFx0XHQ6IDYgZmxvYXQzMlxuLy8gcmlnaHQgLyBvZmZzZXQgXHRcdFx0XHQ6IDEgdWludDMyXG4vLyBzcGxpdEF4aXMgLyBpc0xlYWYgKyBjb3VudCBcdDogMSB1aW50MzIgLyAyIHVpbnQxNlxuZXhwb3J0IGZ1bmN0aW9uIGJ1aWxkVHJlZSggYnZoLCBwcmltaXRpdmVCb3VuZHMsIG9mZnNldCwgY291bnQsIG9wdGlvbnMsIGxvYWRSYW5nZSApIHtcblxuXHQvLyBleHBhbmQgdmFyaWFibGVzXG5cdGNvbnN0IHtcblx0XHRtYXhEZXB0aCxcblx0XHR2ZXJib3NlLFxuXHRcdHRhcmdldExlYWZTaXplLFxuXHRcdF9zdHJpY3RMZWFmU2l6ZSA9IEluZmluaXR5LFxuXHRcdHN0cmF0ZWd5LFxuXHRcdG9uUHJvZ3Jlc3MsXG5cdFx0dXNlU2hhcmVkQXJyYXlCdWZmZXIgPSBmYWxzZSxcblx0fSA9IG9wdGlvbnM7XG5cblx0Y29uc3QgcGFydGl0aW9uQnVmZmVyID0gYnZoLnByaW1pdGl2ZUJ1ZmZlcjtcblx0Y29uc3QgcGFydGl0aW9uU3RyaWRlID0gYnZoLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZTtcblxuXHQvLyBhIGJpbmFyeSB0cmVlIHdpdGggYXQgbGVhc3Qgb25lIHByaW1pdGl2ZSBwZXIgbGVhZiBoYXMgYXQgbW9zdCAybiAtIDEgbm9kZXMuIEdyb3VwIHJhbmdlcyB0aGF0XG5cdC8vIGRvbid0IGxpbmUgdXAgd2l0aCB0cmlhbmdsZXMgZ2l2ZSBhIGZyYWN0aW9uYWwgY291bnQuXG5cdGNvbnN0IEJ1ZmZlckNvbnN0cnVjdG9yID0gdXNlU2hhcmVkQXJyYXlCdWZmZXIgPyBTaGFyZWRBcnJheUJ1ZmZlciA6IEFycmF5QnVmZmVyO1xuXHRjb25zdCBidWZmZXIgPSBuZXcgQnVmZmVyQ29uc3RydWN0b3IoIEJZVEVTX1BFUl9OT0RFICogTWF0aC5tYXgoIDEsIDIgKiBNYXRoLmNlaWwoIGNvdW50ICkgLSAxICkgKTtcblx0Y29uc3QgZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cdGNvbnN0IHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblx0Y29uc3QgdWludDE2QXJyYXkgPSBuZXcgVWludDE2QXJyYXkoIGJ1ZmZlciApO1xuXHRsZXQgbm9kZUNvdW50ID0gMDtcblx0bGV0IHJlYWNoZWRNYXhEZXB0aCA9IGZhbHNlO1xuXG5cdGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBfbm9kZUJvdW5kcywgX2NlbnRyb2lkQm91bmRzICk7XG5cdHNwbGl0Tm9kZSggb2Zmc2V0LCBjb3VudCwgMCApO1xuXHRyZXR1cm4gYnVmZmVyLnNsaWNlKCAwLCBub2RlQ291bnQgKiBCWVRFU19QRVJfTk9ERSApO1xuXG5cdGZ1bmN0aW9uIHRyaWdnZXJQcm9ncmVzcyggcHJpbWl0aXZlc1Byb2Nlc3NlZCApIHtcblxuXHRcdGlmICggb25Qcm9ncmVzcyApIHtcblxuXHRcdFx0b25Qcm9ncmVzcyggKCBwcmltaXRpdmVzUHJvY2Vzc2VkIC0gbG9hZFJhbmdlLm9mZnNldCApIC8gbG9hZFJhbmdlLmNvdW50ICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdGZ1bmN0aW9uIHdyaXRlTGVhZiggbm9kZTMyLCBvZmZzZXQsIGNvdW50ICkge1xuXG5cdFx0Y29uc3Qgbm9kZTE2ID0gbm9kZTMyICogMjtcblx0XHR1aW50MzJBcnJheVsgbm9kZTMyICsgNiBdID0gb2Zmc2V0O1xuXHRcdHVpbnQxNkFycmF5WyBub2RlMTYgKyAxNCBdID0gY291bnQ7XG5cdFx0dWludDE2QXJyYXlbIG5vZGUxNiArIDE1IF0gPSBJU19MRUFGTk9ERV9GTEFHO1xuXHRcdHRyaWdnZXJQcm9ncmVzcyggb2Zmc2V0ICsgY291bnQgKTtcblxuXHR9XG5cblx0Ly8gd3JpdGVzIHRoZSBub2RlIHdob3NlIGJvdW5kcyBhcmUgaW4gXCJfbm9kZUJvdW5kc1wiIGFuZCBlaXRoZXIgcmVjdXJzaXZlbHkgc3BsaXRzIGl0LCBjcmVhdGluZyBsZWZ0IGFuZCByaWdodFxuXHQvLyBzdWJ0cmVlcyBmb3IgaXQsIG9yIG1ha2VzIGl0IGEgbGVhZiBub2RlLCByZWNvcmRpbmcgdGhlIG9mZnNldCBhbmQgY291bnQgb2YgaXRzIHByaW1pdGl2ZXMuXG5cdGZ1bmN0aW9uIHNwbGl0Tm9kZSggb2Zmc2V0LCBjb3VudCwgZGVwdGggKSB7XG5cblx0XHRjb25zdCBub2RlSW5kZXggPSBub2RlQ291bnQgKys7XG5cdFx0Y29uc3Qgbm9kZTMyID0gbm9kZUluZGV4ICogVUlOVDMyX1BFUl9OT0RFO1xuXHRcdGZsb2F0MzJBcnJheS5zZXQoIF9ub2RlQm91bmRzLCBub2RlMzIgKTtcblxuXHRcdGlmICggISByZWFjaGVkTWF4RGVwdGggJiYgZGVwdGggPj0gbWF4RGVwdGggKSB7XG5cblx0XHRcdHJlYWNoZWRNYXhEZXB0aCA9IHRydWU7XG5cdFx0XHRpZiAoIHZlcmJvc2UgKSB7XG5cblx0XHRcdFx0Y29uc29sZS53YXJuKCBgQlZIOiBNYXggZGVwdGggb2YgJHsgbWF4RGVwdGggfSByZWFjaGVkIHdoZW4gZ2VuZXJhdGluZyBCVkguIENvbnNpZGVyIGluY3JlYXNpbmcgbWF4RGVwdGguYCApO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBBIGhhcmQgZ3VhcmFudGVlIHRoYXQgbm8gbGVhZiBleGNlZWRzIFwiX3N0cmljdExlYWZTaXplXCIgcHJpbWl0aXZlcy4gV2hlbiB0aGlzIG5vZGUgaXMgb3ZlclxuXHRcdC8vIHRoYXQgbGltaXQgaXQgbXVzdCBrZWVwIHNwbGl0dGluZyByZWdhcmRsZXNzIG9mIHRoZSBoZXVyaXN0aWMuXG5cdFx0Y29uc3QgbXVzdFNwbGl0ID0gY291bnQgPiBfc3RyaWN0TGVhZlNpemU7XG5cblx0XHQvLyBlYXJseSBvdXQgaWYgd2UndmUgbWV0IG91ciBjYXBhY2l0eSAtIHVubGVzcyB0aGUgc3RyaWN0IGd1YXJhbnRlZSBzdGlsbCByZXF1aXJlcyBhIHNwbGl0XG5cdFx0aWYgKCAoIGNvdW50IDw9IHRhcmdldExlYWZTaXplICYmICEgbXVzdFNwbGl0ICkgfHwgZGVwdGggPj0gbWF4RGVwdGggKSB7XG5cblx0XHRcdHdyaXRlTGVhZiggbm9kZTMyLCBvZmZzZXQsIGNvdW50ICk7XG5cdFx0XHRyZXR1cm47XG5cblx0XHR9XG5cblx0XHQvLyBGaW5kIHdoZXJlIHRvIHNwbGl0IHRoZSB2b2x1bWVcblx0XHRjb25zdCBzcGxpdCA9IGdldE9wdGltYWxTcGxpdCggX25vZGVCb3VuZHMsIF9jZW50cm9pZEJvdW5kcywgcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGNvdW50LCBzdHJhdGVneSApO1xuXHRcdGxldCBzcGxpdE9mZnNldCA9IHNwbGl0LmF4aXMgPT09IC0gMSA/IC0gMSA6IHBhcnRpdGlvbiggcGFydGl0aW9uQnVmZmVyLCBwYXJ0aXRpb25TdHJpZGUsIHByaW1pdGl2ZUJvdW5kcywgb2Zmc2V0LCBjb3VudCwgc3BsaXQgKTtcblxuXHRcdC8vIElmIHRoZSBoZXVyaXN0aWMgY2FuJ3QgcHJvZHVjZSBhIHVzYWJsZSBzcGxpdCB0aGVuIG1ha2UgYSBsZWFmIHVubGVzcyB0aGUgc3RyaWN0IGd1YXJhbnRlZSByZXF1aXJlcyB0aGUgc3BsaXQgLVxuXHRcdC8vIGluIHdoaWNoIGNhc2UgZm9yY2UgYW4gYXJiaXRyYXJ5IG1lZGlhbiBzcGxpdC4gVGhlIGF4aXMgY29tZXMgZnJvbSB0aGUgbm9kZSBib3VuZHMgc28gcGFyYWxsZWwgYW5kIHNlcmlhbFxuXHRcdC8vIGJ1aWxkcyBwcm9kdWNlIGlkZW50aWNhbCB0cmVlcy5cblx0XHRpZiAoIHNwbGl0LmF4aXMgPT09IC0gMSB8fCBzcGxpdE9mZnNldCA9PT0gb2Zmc2V0IHx8IHNwbGl0T2Zmc2V0ID09PSBvZmZzZXQgKyBjb3VudCApIHtcblxuXHRcdFx0aWYgKCAhIG11c3RTcGxpdCApIHtcblxuXHRcdFx0XHR3cml0ZUxlYWYoIG5vZGUzMiwgb2Zmc2V0LCBjb3VudCApO1xuXHRcdFx0XHRyZXR1cm47XG5cblx0XHRcdH1cblxuXHRcdFx0c3BsaXQuYXhpcyA9IE1hdGgubWF4KCAwLCBnZXRMb25nZXN0RWRnZUluZGV4KCBfbm9kZUJvdW5kcyApICk7XG5cdFx0XHRzcGxpdE9mZnNldCA9IG9mZnNldCArIE1hdGgubWF4KCAxLCBNYXRoLmZsb29yKCBjb3VudCAvIDIgKSApO1xuXG5cdFx0fVxuXG5cdFx0dWludDMyQXJyYXlbIG5vZGUzMiArIDcgXSA9IHNwbGl0LmF4aXM7XG5cblx0XHQvLyB0aGUgbGVmdCBjaGlsZCBkaXJlY3RseSBmb2xsb3dzIHRoaXMgbm9kZVxuXHRcdGNvbnN0IGxlZnRDb3VudCA9IHNwbGl0T2Zmc2V0IC0gb2Zmc2V0O1xuXHRcdGdldEJvdW5kcyggcHJpbWl0aXZlQm91bmRzLCBvZmZzZXQsIGxlZnRDb3VudCwgX25vZGVCb3VuZHMsIF9jZW50cm9pZEJvdW5kcyApO1xuXHRcdHNwbGl0Tm9kZSggb2Zmc2V0LCBsZWZ0Q291bnQsIGRlcHRoICsgMSApO1xuXG5cdFx0Ly8gdGhlIHJpZ2h0IGNoaWxkIGZvbGxvd3MgdGhlIGxlZnQgc3VidHJlZSwgc3RvcmVkIGFzIGFuIG9mZnNldCByZWxhdGl2ZSB0byB0aGlzIG5vZGVcblx0XHRjb25zdCByZWxhdGl2ZVJpZ2h0SW5kZXggPSBub2RlQ291bnQgLSBub2RlSW5kZXg7XG5cdFx0aWYgKCByZWxhdGl2ZVJpZ2h0SW5kZXggPiBNQVhfUE9JTlRFUiApIHtcblxuXHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogQ2Fubm90IHN0b3JlIHJlbGF0aXZlIGNoaWxkIG5vZGUgb2Zmc2V0IGdyZWF0ZXIgdGhhbiAzMiBiaXRzLicgKTtcblxuXHRcdH1cblxuXHRcdHVpbnQzMkFycmF5WyBub2RlMzIgKyA2IF0gPSByZWxhdGl2ZVJpZ2h0SW5kZXg7XG5cblx0XHRjb25zdCByaWdodENvdW50ID0gY291bnQgLSBsZWZ0Q291bnQ7XG5cdFx0Z2V0Qm91bmRzKCBwcmltaXRpdmVCb3VuZHMsIHNwbGl0T2Zmc2V0LCByaWdodENvdW50LCBfbm9kZUJvdW5kcywgX2NlbnRyb2lkQm91bmRzICk7XG5cdFx0c3BsaXROb2RlKCBzcGxpdE9mZnNldCwgcmlnaHRDb3VudCwgZGVwdGggKyAxICk7XG5cblx0fVxuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBidWlsZFBhY2tlZFRyZWUoIGJ2aCwgb3B0aW9ucyApIHtcblxuXHQvLyBnZXQgdGhlIHJhbmdlIG9mIGJ1ZmZlciBkYXRhIHRvIGNvbnN0cnVjdCAvIGFycmFuZ2Vcblx0Y29uc3Qgcm9vdFJhbmdlcyA9IGJ2aC5nZXRSb290UmFuZ2VzKCBvcHRpb25zLnJhbmdlICk7XG5cdGNvbnN0IGZpcnN0UmFuZ2UgPSByb290UmFuZ2VzWyAwIF07XG5cdGNvbnN0IGxhc3RSYW5nZSA9IHJvb3RSYW5nZXNbIHJvb3RSYW5nZXMubGVuZ3RoIC0gMSBdO1xuXHRjb25zdCBmdWxsUmFuZ2UgPSB7XG5cdFx0b2Zmc2V0OiBmaXJzdFJhbmdlLm9mZnNldCxcblx0XHRjb3VudDogbGFzdFJhbmdlLm9mZnNldCArIGxhc3RSYW5nZS5jb3VudCAtIGZpcnN0UmFuZ2Uub2Zmc2V0LFxuXHR9O1xuXG5cdC8vIGNvbnN0cnVjdCB0aGUgcHJpbWl0aXZlIGJvdW5kcyBmb3Igc29ydGluZ1xuXHRjb25zdCBwcmltaXRpdmVCb3VuZHMgPSBuZXcgRmxvYXQzMkFycmF5KCA2ICogZnVsbFJhbmdlLmNvdW50ICk7XG5cdHByaW1pdGl2ZUJvdW5kcy5vZmZzZXQgPSBmdWxsUmFuZ2Uub2Zmc2V0O1xuXHRidmguY29tcHV0ZVByaW1pdGl2ZUJvdW5kcyggZnVsbFJhbmdlLm9mZnNldCwgZnVsbFJhbmdlLmNvdW50LCBwcmltaXRpdmVCb3VuZHMgKTtcblxuXHQvLyBCdWlsZCBCVkggcm9vdHNcblx0YnZoLl9yb290cyA9IHJvb3RSYW5nZXMubWFwKCByYW5nZSA9PiB7XG5cblx0XHRyZXR1cm4gYnVpbGRUcmVlKCBidmgsIHByaW1pdGl2ZUJvdW5kcywgcmFuZ2Uub2Zmc2V0LCByYW5nZS5jb3VudCwgb3B0aW9ucywgZnVsbFJhbmdlICk7XG5cblx0fSApO1xuXG59XG4iLCAiaW1wb3J0IHsgQm94MyB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IENPTlRBSU5FRCwgVUlOVDMyX1BFUl9OT0RFIH0gZnJvbSAnLi4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGFycmF5VG9Cb3ggfSBmcm9tICcuLi8uLi91dGlscy9BcnJheUJveFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBQcmltaXRpdmVQb29sIH0gZnJvbSAnLi4vLi4vdXRpbHMvUHJpbWl0aXZlUG9vbC5qcyc7XG5pbXBvcnQgeyBDT1VOVCwgT0ZGU0VULCBMRUZUX05PREUsIFJJR0hUX05PREUsIElTX0xFQUYsIEJPVU5ESU5HX0RBVEFfSU5ERVggfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5cbmxldCBfYm94MSwgX2JveDI7XG5jb25zdCBib3hTdGFjayA9IFtdO1xuY29uc3QgYm94UG9vbCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUHJpbWl0aXZlUG9vbCggKCkgPT4gbmV3IEJveDMoKSApO1xuXG5leHBvcnQgZnVuY3Rpb24gc2hhcGVjYXN0KCBidmgsIHJvb3QsIGludGVyc2VjdHNCb3VuZHMsIGludGVyc2VjdHNSYW5nZSwgYm91bmRzVHJhdmVyc2VPcmRlciwgbm9kZU9mZnNldCApIHtcblxuXHQvLyBzZXR1cFxuXHRfYm94MSA9IGJveFBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdF9ib3gyID0gYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0Ym94U3RhY2sucHVzaCggX2JveDEsIF9ib3gyICk7XG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0Y29uc3QgcmVzdWx0ID0gc2hhcGVjYXN0VHJhdmVyc2UoIDAsIGJ2aC5nZW9tZXRyeSwgaW50ZXJzZWN0c0JvdW5kcywgaW50ZXJzZWN0c1JhbmdlLCBib3VuZHNUcmF2ZXJzZU9yZGVyLCBub2RlT2Zmc2V0ICk7XG5cblx0Ly8gY2xlYW51cFxuXHRCdWZmZXJTdGFjay5jbGVhckJ1ZmZlcigpO1xuXHRib3hQb29sLnJlbGVhc2VQcmltaXRpdmUoIF9ib3gxICk7XG5cdGJveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggX2JveDIgKTtcblx0Ym94U3RhY2sucG9wKCk7XG5cdGJveFN0YWNrLnBvcCgpO1xuXG5cdGNvbnN0IGxlbmd0aCA9IGJveFN0YWNrLmxlbmd0aDtcblx0aWYgKCBsZW5ndGggPiAwICkge1xuXG5cdFx0X2JveDIgPSBib3hTdGFja1sgbGVuZ3RoIC0gMSBdO1xuXHRcdF9ib3gxID0gYm94U3RhY2tbIGxlbmd0aCAtIDIgXTtcblxuXHR9XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBzaGFwZWNhc3RUcmF2ZXJzZShcblx0bm9kZUluZGV4MzIsXG5cdGdlb21ldHJ5LFxuXHRpbnRlcnNlY3RzQm91bmRzRnVuYyxcblx0aW50ZXJzZWN0c1JhbmdlRnVuYyxcblx0bm9kZVNjb3JlRnVuYyA9IG51bGwsXG5cdG5vZGVJbmRleE9mZnNldCA9IDAsIC8vIG9mZnNldCBmb3IgdW5pcXVlIG5vZGUgaWRlbnRpZmllclxuXHRkZXB0aCA9IDBcbikge1xuXG5cdGNvbnN0IHsgZmxvYXQzMkFycmF5LCB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRsZXQgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cblx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cdGlmICggaXNMZWFmICkge1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBub2RlSW5kZXgzMiApLCBmbG9hdDMyQXJyYXksIF9ib3gxICk7XG5cdFx0cmV0dXJuIGludGVyc2VjdHNSYW5nZUZ1bmMoIG9mZnNldCwgY291bnQsIGZhbHNlLCBkZXB0aCwgbm9kZUluZGV4T2Zmc2V0ICsgbm9kZUluZGV4MzIgLyBVSU5UMzJfUEVSX05PREUsIF9ib3gxICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdGNvbnN0IGxlZnQgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRsZXQgYzEgPSBsZWZ0O1xuXHRcdGxldCBjMiA9IHJpZ2h0O1xuXG5cdFx0bGV0IHNjb3JlMSwgc2NvcmUyO1xuXHRcdGxldCBib3gxLCBib3gyO1xuXHRcdGlmICggbm9kZVNjb3JlRnVuYyApIHtcblxuXHRcdFx0Ym94MSA9IF9ib3gxO1xuXHRcdFx0Ym94MiA9IF9ib3gyO1xuXG5cdFx0XHQvLyBib3VuZGluZyBkYXRhIGlzIG5vdCBvZmZzZXRcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGMxICksIGZsb2F0MzJBcnJheSwgYm94MSApO1xuXHRcdFx0YXJyYXlUb0JveCggQk9VTkRJTkdfREFUQV9JTkRFWCggYzIgKSwgZmxvYXQzMkFycmF5LCBib3gyICk7XG5cblx0XHRcdHNjb3JlMSA9IG5vZGVTY29yZUZ1bmMoIGJveDEgKTtcblx0XHRcdHNjb3JlMiA9IG5vZGVTY29yZUZ1bmMoIGJveDIgKTtcblxuXHRcdFx0aWYgKCBzY29yZTIgPCBzY29yZTEgKSB7XG5cblx0XHRcdFx0YzEgPSByaWdodDtcblx0XHRcdFx0YzIgPSBsZWZ0O1xuXG5cdFx0XHRcdGNvbnN0IHRlbXAgPSBzY29yZTE7XG5cdFx0XHRcdHNjb3JlMSA9IHNjb3JlMjtcblx0XHRcdFx0c2NvcmUyID0gdGVtcDtcblxuXHRcdFx0XHRib3gxID0gYm94Mjtcblx0XHRcdFx0Ly8gYm94MiBpcyBhbHdheXMgc2V0IGJlZm9yZSB1c2UgYmVsb3dcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gQ2hlY2sgYm94IDEgaW50ZXJzZWN0aW9uXG5cdFx0aWYgKCAhIGJveDEgKSB7XG5cblx0XHRcdGJveDEgPSBfYm94MTtcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGMxICksIGZsb2F0MzJBcnJheSwgYm94MSApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgaXNDMUxlYWYgPSBJU19MRUFGKCBjMSAqIDIsIHVpbnQxNkFycmF5ICk7XG5cdFx0Y29uc3QgYzFJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzQm91bmRzRnVuYyggYm94MSwgaXNDMUxlYWYsIHNjb3JlMSwgZGVwdGggKyAxLCBub2RlSW5kZXhPZmZzZXQgKyBjMSAvIFVJTlQzMl9QRVJfTk9ERSApO1xuXG5cdFx0bGV0IGMxU3RvcFRyYXZlcnNhbDtcblx0XHRpZiAoIGMxSW50ZXJzZWN0aW9uID09PSBDT05UQUlORUQgKSB7XG5cblx0XHRcdGNvbnN0IG9mZnNldCA9IGdldExlZnRPZmZzZXQoIGMxICk7XG5cdFx0XHRjb25zdCBlbmQgPSBnZXRSaWdodEVuZE9mZnNldCggYzEgKTtcblx0XHRcdGNvbnN0IGNvdW50ID0gZW5kIC0gb2Zmc2V0O1xuXG5cdFx0XHRjMVN0b3BUcmF2ZXJzYWwgPSBpbnRlcnNlY3RzUmFuZ2VGdW5jKCBvZmZzZXQsIGNvdW50LCB0cnVlLCBkZXB0aCArIDEsIG5vZGVJbmRleE9mZnNldCArIGMxIC8gVUlOVDMyX1BFUl9OT0RFLCBib3gxICk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjMVN0b3BUcmF2ZXJzYWwgPVxuXHRcdFx0XHRjMUludGVyc2VjdGlvbiAmJlxuXHRcdFx0XHRzaGFwZWNhc3RUcmF2ZXJzZShcblx0XHRcdFx0XHRjMSxcblx0XHRcdFx0XHRnZW9tZXRyeSxcblx0XHRcdFx0XHRpbnRlcnNlY3RzQm91bmRzRnVuYyxcblx0XHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2VGdW5jLFxuXHRcdFx0XHRcdG5vZGVTY29yZUZ1bmMsXG5cdFx0XHRcdFx0bm9kZUluZGV4T2Zmc2V0LFxuXHRcdFx0XHRcdGRlcHRoICsgMVxuXHRcdFx0XHQpO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBjMVN0b3BUcmF2ZXJzYWwgKSByZXR1cm4gdHJ1ZTtcblxuXHRcdC8vIENoZWNrIGJveCAyIGludGVyc2VjdGlvblxuXHRcdC8vIGNhY2hlZCBib3gyIHdpbGwgaGF2ZSBiZWVuIG92ZXJ3cml0dGVuIGJ5IHByZXZpb3VzIHRyYXZlcnNhbFxuXHRcdGJveDIgPSBfYm94Mjtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjMiApLCBmbG9hdDMyQXJyYXksIGJveDIgKTtcblxuXHRcdGNvbnN0IGlzQzJMZWFmID0gSVNfTEVBRiggYzIgKiAyLCB1aW50MTZBcnJheSApO1xuXHRcdGNvbnN0IGMySW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c0JvdW5kc0Z1bmMoIGJveDIsIGlzQzJMZWFmLCBzY29yZTIsIGRlcHRoICsgMSwgbm9kZUluZGV4T2Zmc2V0ICsgYzIgLyBVSU5UMzJfUEVSX05PREUgKTtcblxuXHRcdGxldCBjMlN0b3BUcmF2ZXJzYWw7XG5cdFx0aWYgKCBjMkludGVyc2VjdGlvbiA9PT0gQ09OVEFJTkVEICkge1xuXG5cdFx0XHRjb25zdCBvZmZzZXQgPSBnZXRMZWZ0T2Zmc2V0KCBjMiApO1xuXHRcdFx0Y29uc3QgZW5kID0gZ2V0UmlnaHRFbmRPZmZzZXQoIGMyICk7XG5cdFx0XHRjb25zdCBjb3VudCA9IGVuZCAtIG9mZnNldDtcblxuXHRcdFx0YzJTdG9wVHJhdmVyc2FsID0gaW50ZXJzZWN0c1JhbmdlRnVuYyggb2Zmc2V0LCBjb3VudCwgdHJ1ZSwgZGVwdGggKyAxLCBub2RlSW5kZXhPZmZzZXQgKyBjMiAvIFVJTlQzMl9QRVJfTk9ERSwgYm94MiApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0YzJTdG9wVHJhdmVyc2FsID1cblx0XHRcdFx0YzJJbnRlcnNlY3Rpb24gJiZcblx0XHRcdFx0c2hhcGVjYXN0VHJhdmVyc2UoXG5cdFx0XHRcdFx0YzIsXG5cdFx0XHRcdFx0Z2VvbWV0cnksXG5cdFx0XHRcdFx0aW50ZXJzZWN0c0JvdW5kc0Z1bmMsXG5cdFx0XHRcdFx0aW50ZXJzZWN0c1JhbmdlRnVuYyxcblx0XHRcdFx0XHRub2RlU2NvcmVGdW5jLFxuXHRcdFx0XHRcdG5vZGVJbmRleE9mZnNldCxcblx0XHRcdFx0XHRkZXB0aCArIDFcblx0XHRcdFx0KTtcblxuXHRcdH1cblxuXHRcdGlmICggYzJTdG9wVHJhdmVyc2FsICkgcmV0dXJuIHRydWU7XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHQvLyBEZWZpbmUgdGhlc2UgaW5zaWRlIHRoZSBmdW5jdGlvbiBzbyBpdCBoYXMgYWNjZXNzIHRvIHRoZSBsb2NhbCB2YXJpYWJsZXMgbmVlZGVkXG5cdFx0Ly8gd2hlbiBjb252ZXJ0aW5nIHRvIHRoZSBidWZmZXIgZXF1aXZhbGVudHNcblx0XHRmdW5jdGlvbiBnZXRMZWZ0T2Zmc2V0KCBub2RlSW5kZXgzMiApIHtcblxuXHRcdFx0Y29uc3QgeyB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRcdFx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdFx0XHQvLyB0cmF2ZXJzZSB1bnRpbCB3ZSBmaW5kIGEgbGVhZlxuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdG5vZGVJbmRleDMyID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0XHRub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdH1cblxuXHRcdGZ1bmN0aW9uIGdldFJpZ2h0RW5kT2Zmc2V0KCBub2RlSW5kZXgzMiApIHtcblxuXHRcdFx0Y29uc3QgeyB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRcdFx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdFx0XHQvLyB0cmF2ZXJzZSB1bnRpbCB3ZSBmaW5kIGEgbGVhZlxuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdC8vIGFkanVzdCBvZmZzZXQgdG8gcG9pbnQgdG8gdGhlIHJpZ2h0IG5vZGVcblx0XHRcdFx0bm9kZUluZGV4MzIgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0bm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cblx0XHRcdH1cblxuXHRcdFx0Ly8gcmV0dXJuIHRoZSBlbmQgb2Zmc2V0IG9mIHRoZSB0cmlhbmdsZSByYW5nZVxuXHRcdFx0cmV0dXJuIE9GRlNFVCggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICkgKyBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG4iLCAiZXhwb3J0IGNsYXNzIFByaW1pdGl2ZVBvb2wge1xuXG5cdGNvbnN0cnVjdG9yKCBnZXROZXdQcmltaXRpdmUgKSB7XG5cblx0XHR0aGlzLl9nZXROZXdQcmltaXRpdmUgPSBnZXROZXdQcmltaXRpdmU7XG5cdFx0dGhpcy5fcHJpbWl0aXZlcyA9IFtdO1xuXG5cdH1cblxuXHRnZXRQcmltaXRpdmUoKSB7XG5cblx0XHRjb25zdCBwcmltaXRpdmVzID0gdGhpcy5fcHJpbWl0aXZlcztcblx0XHRpZiAoIHByaW1pdGl2ZXMubGVuZ3RoID09PSAwICkge1xuXG5cdFx0XHRyZXR1cm4gdGhpcy5fZ2V0TmV3UHJpbWl0aXZlKCk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gcHJpbWl0aXZlcy5wb3AoKTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmVsZWFzZVByaW1pdGl2ZSggcHJpbWl0aXZlICkge1xuXG5cdFx0dGhpcy5fcHJpbWl0aXZlcy5wdXNoKCBwcmltaXRpdmUgKTtcblxuXHR9XG5cbn1cbiIsICJjbGFzcyBfQnVmZmVyU3RhY2sge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0dGhpcy5mbG9hdDMyQXJyYXkgPSBudWxsO1xuXHRcdHRoaXMudWludDE2QXJyYXkgPSBudWxsO1xuXHRcdHRoaXMudWludDMyQXJyYXkgPSBudWxsO1xuXG5cdFx0Y29uc3Qgc3RhY2sgPSBbXTtcblx0XHRsZXQgcHJldkJ1ZmZlciA9IG51bGw7XG5cdFx0dGhpcy5zZXRCdWZmZXIgPSBidWZmZXIgPT4ge1xuXG5cdFx0XHRpZiAoIHByZXZCdWZmZXIgKSB7XG5cblx0XHRcdFx0c3RhY2sucHVzaCggcHJldkJ1ZmZlciApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHByZXZCdWZmZXIgPSBidWZmZXI7XG5cdFx0XHR0aGlzLmZsb2F0MzJBcnJheSA9IG5ldyBGbG9hdDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdFx0dGhpcy51aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0XHR0aGlzLnVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblxuXHRcdH07XG5cblx0XHR0aGlzLmNsZWFyQnVmZmVyID0gKCkgPT4ge1xuXG5cdFx0XHRwcmV2QnVmZmVyID0gbnVsbDtcblx0XHRcdHRoaXMuZmxvYXQzMkFycmF5ID0gbnVsbDtcblx0XHRcdHRoaXMudWludDE2QXJyYXkgPSBudWxsO1xuXHRcdFx0dGhpcy51aW50MzJBcnJheSA9IG51bGw7XG5cblx0XHRcdGlmICggc3RhY2subGVuZ3RoICE9PSAwICkge1xuXG5cdFx0XHRcdHRoaXMuc2V0QnVmZmVyKCBzdGFjay5wb3AoKSApO1xuXG5cdFx0XHR9XG5cblx0XHR9O1xuXG5cdH1cblxufVxuXG5leHBvcnQgY29uc3QgQnVmZmVyU3RhY2sgPSAvKiBAX19QVVJFX18gKi8gbmV3IF9CdWZmZXJTdGFjaygpO1xuIiwgImltcG9ydCB7IEJveDMsIE1hdHJpeDQgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IEJPVU5ESU5HX0RBVEFfSU5ERVgsIENPVU5ULCBJU19MRUFGLCBMRUZUX05PREUsIE9GRlNFVCwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBhcnJheVRvQm94IH0gZnJvbSAnLi4vLi4vdXRpbHMvQXJyYXlCb3hVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgUHJpbWl0aXZlUG9vbCB9IGZyb20gJy4uLy4uL3V0aWxzL1ByaW1pdGl2ZVBvb2wuanMnO1xuaW1wb3J0IHsgQllURVNfUEVSX05PREUsIFVJTlQzMl9QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5cbmNvbnN0IF9idWZmZXJTdGFjazEgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJ1ZmZlclN0YWNrLmNvbnN0cnVjdG9yKCk7XG5jb25zdCBfYnVmZmVyU3RhY2syID0gLyogQF9fUFVSRV9fICovIG5ldyBCdWZmZXJTdGFjay5jb25zdHJ1Y3RvcigpO1xuY29uc3QgX2JveFBvb2wgPSAvKiBAX19QVVJFX18gKi8gbmV3IFByaW1pdGl2ZVBvb2woICgpID0+IG5ldyBCb3gzKCkgKTtcbmNvbnN0IF9sZWZ0Qm94MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQm94MygpO1xuY29uc3QgX3JpZ2h0Qm94MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQm94MygpO1xuXG5jb25zdCBfbGVmdEJveDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IF9yaWdodEJveDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcblxubGV0IF9hY3RpdmUgPSBmYWxzZTtcblxuZXhwb3J0IGZ1bmN0aW9uIGJ2aGNhc3QoIGJ2aCwgb3RoZXJCdmgsIG1hdHJpeFRvTG9jYWwsIGludGVyc2VjdHNSYW5nZXMgKSB7XG5cblx0aWYgKCBfYWN0aXZlICkge1xuXG5cdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogUmVjdXJzaXZlIGNhbGxzIHRvIGJ2aGNhc3Qgbm90IHN1cHBvcnRlZC4nICk7XG5cblx0fVxuXG5cdF9hY3RpdmUgPSB0cnVlO1xuXG5cdGNvbnN0IHJvb3RzID0gYnZoLl9yb290cztcblx0Y29uc3Qgb3RoZXJSb290cyA9IG90aGVyQnZoLl9yb290cztcblx0bGV0IHJlc3VsdDtcblx0bGV0IG5vZGVPZmZzZXQxID0gMDtcblx0bGV0IG5vZGVPZmZzZXQyID0gMDtcblx0Y29uc3QgaW52TWF0ID0gbmV3IE1hdHJpeDQoKS5jb3B5KCBtYXRyaXhUb0xvY2FsICkuaW52ZXJ0KCk7XG5cblx0Ly8gaXRlcmF0ZSBvdmVyIHRoZSBmaXJzdCBzZXQgb2Ygcm9vdHNcblx0Zm9yICggbGV0IGkgPSAwLCBpbCA9IHJvb3RzLmxlbmd0aDsgaSA8IGlsOyBpICsrICkge1xuXG5cdFx0X2J1ZmZlclN0YWNrMS5zZXRCdWZmZXIoIHJvb3RzWyBpIF0gKTtcblx0XHRub2RlT2Zmc2V0MiA9IDA7XG5cblx0XHQvLyBwcmVwIHRoZSBpbml0aWFsIHJvb3QgYm94XG5cdFx0Y29uc3QgbG9jYWxCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCAwICksIF9idWZmZXJTdGFjazEuZmxvYXQzMkFycmF5LCBsb2NhbEJveCApO1xuXHRcdGxvY2FsQm94LmFwcGx5TWF0cml4NCggaW52TWF0ICk7XG5cblx0XHQvLyBpdGVyYXRlIG92ZXIgdGhlIHNlY29uZCBzZXQgb2Ygcm9vdHNcblx0XHRmb3IgKCBsZXQgaiA9IDAsIGpsID0gb3RoZXJSb290cy5sZW5ndGg7IGogPCBqbDsgaiArKyApIHtcblxuXHRcdFx0X2J1ZmZlclN0YWNrMi5zZXRCdWZmZXIoIG90aGVyUm9vdHNbIGogXSApO1xuXG5cdFx0XHRyZXN1bHQgPSBfdHJhdmVyc2UoXG5cdFx0XHRcdDAsIDAsIG1hdHJpeFRvTG9jYWwsIGludk1hdCwgaW50ZXJzZWN0c1Jhbmdlcyxcblx0XHRcdFx0bm9kZU9mZnNldDEsIG5vZGVPZmZzZXQyLCAwLCAwLFxuXHRcdFx0XHRsb2NhbEJveCxcblx0XHRcdCk7XG5cblx0XHRcdF9idWZmZXJTdGFjazIuY2xlYXJCdWZmZXIoKTtcblx0XHRcdG5vZGVPZmZzZXQyICs9IG90aGVyUm9vdHNbIGogXS5ieXRlTGVuZ3RoIC8gQllURVNfUEVSX05PREU7XG5cblx0XHRcdGlmICggcmVzdWx0ICkge1xuXG5cdFx0XHRcdGJyZWFrO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyByZWxlYXNlIHN0YWNrIGluZm9cblx0XHRfYm94UG9vbC5yZWxlYXNlUHJpbWl0aXZlKCBsb2NhbEJveCApO1xuXHRcdF9idWZmZXJTdGFjazEuY2xlYXJCdWZmZXIoKTtcblx0XHRub2RlT2Zmc2V0MSArPSByb290c1sgaSBdLmJ5dGVMZW5ndGggLyBCWVRFU19QRVJfTk9ERTtcblxuXHRcdGlmICggcmVzdWx0ICkge1xuXG5cdFx0XHRicmVhaztcblxuXHRcdH1cblxuXHR9XG5cblx0X2FjdGl2ZSA9IGZhbHNlO1xuXHRyZXR1cm4gcmVzdWx0O1xuXG59XG5cbmZ1bmN0aW9uIF90cmF2ZXJzZShcblx0bm9kZTFJbmRleDMyLFxuXHRub2RlMkluZGV4MzIsXG5cdG1hdHJpeDJ0bzEsXG5cdG1hdHJpeDF0bzIsXG5cdGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXG5cdC8vIG9mZnNldHMgZm9yIGlkc1xuXHRub2RlMUluZGV4T2Zmc2V0ID0gMCxcblx0bm9kZTJJbmRleE9mZnNldCA9IDAsXG5cblx0Ly8gdHJlZSBkZXB0aFxuXHRkZXB0aDEgPSAwLFxuXHRkZXB0aDIgPSAwLFxuXG5cdGN1cnJCb3ggPSBudWxsLFxuXHRyZXZlcnNlZCA9IGZhbHNlLFxuXG4pIHtcblxuXHQvLyBnZXQgdGhlIGJ1ZmZlciBzdGFja3MgYXNzb2NpYXRlZCB3aXRoIHRoZSBjdXJyZW50IGluZGljZXNcblx0bGV0IGJ1ZmZlclN0YWNrMSwgYnVmZmVyU3RhY2syO1xuXHRpZiAoIHJldmVyc2VkICkge1xuXG5cdFx0YnVmZmVyU3RhY2sxID0gX2J1ZmZlclN0YWNrMjtcblx0XHRidWZmZXJTdGFjazIgPSBfYnVmZmVyU3RhY2sxO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRidWZmZXJTdGFjazEgPSBfYnVmZmVyU3RhY2sxO1xuXHRcdGJ1ZmZlclN0YWNrMiA9IF9idWZmZXJTdGFjazI7XG5cblx0fVxuXG5cdC8vIGdldCB0aGUgbG9jYWwgaW5zdGFuY2VzIG9mIHRoZSB0eXBlZCBidWZmZXJzXG5cdGNvbnN0XG5cdFx0ZmxvYXQzMkFycmF5MSA9IGJ1ZmZlclN0YWNrMS5mbG9hdDMyQXJyYXksXG5cdFx0dWludDMyQXJyYXkxID0gYnVmZmVyU3RhY2sxLnVpbnQzMkFycmF5LFxuXHRcdHVpbnQxNkFycmF5MSA9IGJ1ZmZlclN0YWNrMS51aW50MTZBcnJheSxcblx0XHRmbG9hdDMyQXJyYXkyID0gYnVmZmVyU3RhY2syLmZsb2F0MzJBcnJheSxcblx0XHR1aW50MzJBcnJheTIgPSBidWZmZXJTdGFjazIudWludDMyQXJyYXksXG5cdFx0dWludDE2QXJyYXkyID0gYnVmZmVyU3RhY2syLnVpbnQxNkFycmF5O1xuXG5cdGNvbnN0IG5vZGUxSW5kZXgxNiA9IG5vZGUxSW5kZXgzMiAqIDI7XG5cdGNvbnN0IG5vZGUySW5kZXgxNiA9IG5vZGUySW5kZXgzMiAqIDI7XG5cdGNvbnN0IGlzTGVhZjEgPSBJU19MRUFGKCBub2RlMUluZGV4MTYsIHVpbnQxNkFycmF5MSApO1xuXHRjb25zdCBpc0xlYWYyID0gSVNfTEVBRiggbm9kZTJJbmRleDE2LCB1aW50MTZBcnJheTIgKTtcblx0bGV0IHJlc3VsdCA9IGZhbHNlO1xuXHRpZiAoIGlzTGVhZjIgJiYgaXNMZWFmMSApIHtcblxuXHRcdC8vIGlmIGJvdGggYm91bmRzIGFyZSBsZWFmIG5vZGVzIHRoZW4gZmlyZSB0aGUgY2FsbGJhY2sgaWYgdGhlIGJveGVzIGludGVyc2VjdFxuXHRcdC8vIE5vdGUgdGhlIFwibm9kZUluZGV4XCIgdmFsdWVzIGFyZSBqdXN0IGludGVuZGVkIHRvIGJlIHVzZWQgYXMgdW5pcXVlIGlkZW50aWZpZXJzIGluIHRoZSB0cmVlIGFuZFxuXHRcdC8vIG5vdCB1c2VkIGZvciBhY2Nlc3NpbmcgZGF0YVxuXHRcdGlmICggcmV2ZXJzZWQgKSB7XG5cblx0XHRcdHJlc3VsdCA9IGludGVyc2VjdHNSYW5nZXNGdW5jKFxuXHRcdFx0XHRPRkZTRVQoIG5vZGUySW5kZXgzMiwgdWludDMyQXJyYXkyICksIENPVU5UKCBub2RlMkluZGV4MzIgKiAyLCB1aW50MTZBcnJheTIgKSxcblx0XHRcdFx0T0ZGU0VUKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApLCBDT1VOVCggbm9kZTFJbmRleDMyICogMiwgdWludDE2QXJyYXkxICksXG5cdFx0XHRcdGRlcHRoMiwgbm9kZTJJbmRleE9mZnNldCArIG5vZGUySW5kZXgzMiAvIFVJTlQzMl9QRVJfTk9ERSxcblx0XHRcdFx0ZGVwdGgxLCBub2RlMUluZGV4T2Zmc2V0ICsgbm9kZTFJbmRleDMyIC8gVUlOVDMyX1BFUl9OT0RFLFxuXHRcdFx0KTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJlc3VsdCA9IGludGVyc2VjdHNSYW5nZXNGdW5jKFxuXHRcdFx0XHRPRkZTRVQoIG5vZGUxSW5kZXgzMiwgdWludDMyQXJyYXkxICksIENPVU5UKCBub2RlMUluZGV4MzIgKiAyLCB1aW50MTZBcnJheTEgKSxcblx0XHRcdFx0T0ZGU0VUKCBub2RlMkluZGV4MzIsIHVpbnQzMkFycmF5MiApLCBDT1VOVCggbm9kZTJJbmRleDMyICogMiwgdWludDE2QXJyYXkyICksXG5cdFx0XHRcdGRlcHRoMSwgbm9kZTFJbmRleE9mZnNldCArIG5vZGUxSW5kZXgzMiAvIFVJTlQzMl9QRVJfTk9ERSxcblx0XHRcdFx0ZGVwdGgyLCBub2RlMkluZGV4T2Zmc2V0ICsgbm9kZTJJbmRleDMyIC8gVUlOVDMyX1BFUl9OT0RFLFxuXHRcdFx0KTtcblxuXHRcdH1cblxuXHR9IGVsc2UgaWYgKCBpc0xlYWYyICkge1xuXG5cdFx0Ly8gU1dBUFxuXHRcdC8vIElmIHdlJ3ZlIHRyYXZlcnNlZCB0byB0aGUgbGVhZiBub2RlIG9uIHRoZSBvdGhlciBidmggdGhlbiB3ZSBuZWVkIHRvIHN3YXAgb3ZlclxuXHRcdC8vIHRvIHRyYXZlcnNlIGRvd24gdGhlIGZpcnN0IG9uZVxuXG5cdFx0Ly8gZ2V0IHRoZSBuZXcgYm94IHRvIHVzZVxuXHRcdGNvbnN0IG5ld0JveCA9IF9ib3hQb29sLmdldFByaW1pdGl2ZSgpO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIG5vZGUySW5kZXgzMiApLCBmbG9hdDMyQXJyYXkyLCBuZXdCb3ggKTtcblx0XHRuZXdCb3guYXBwbHlNYXRyaXg0KCBtYXRyaXgydG8xICk7XG5cblx0XHQvLyBnZXQgdGhlIGNoaWxkIGJvdW5kcyB0byBjaGVjayBiZWZvcmUgdHJhdmVyc2FsXG5cdFx0Y29uc3QgY2wxID0gTEVGVF9OT0RFKCBub2RlMUluZGV4MzIgKTtcblx0XHRjb25zdCBjcjEgPSBSSUdIVF9OT0RFKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMSApLCBmbG9hdDMyQXJyYXkxLCBfbGVmdEJveDEgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjcjEgKSwgZmxvYXQzMkFycmF5MSwgX3JpZ2h0Qm94MSApO1xuXG5cdFx0Ly8gcHJlY29tcHV0ZSB0aGUgaW50ZXJzZWN0aW9ucyBvdGhlcndpc2UgdGhlIGdsb2JhbCBib3hlcyB3aWxsIGJlIG1vZGlmaWVkIGR1cmluZyB0cmF2ZXJzYWxcblx0XHRjb25zdCBpbnRlcnNlY3RDbDEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX2xlZnRCb3gxICk7XG5cdFx0Y29uc3QgaW50ZXJzZWN0Q3IxID0gbmV3Qm94LmludGVyc2VjdHNCb3goIF9yaWdodEJveDEgKTtcblx0XHRyZXN1bHQgPSAoXG5cdFx0XHRpbnRlcnNlY3RDbDEgJiYgX3RyYXZlcnNlKFxuXHRcdFx0XHRub2RlMkluZGV4MzIsIGNsMSwgbWF0cml4MXRvMiwgbWF0cml4MnRvMSwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0bmV3Qm94LCAhIHJldmVyc2VkLFxuXHRcdFx0KVxuXHRcdCkgfHwgKFxuXHRcdFx0aW50ZXJzZWN0Q3IxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0bm9kZTJJbmRleDMyLCBjcjEsIG1hdHJpeDF0bzIsIG1hdHJpeDJ0bzEsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRub2RlMkluZGV4T2Zmc2V0LCBub2RlMUluZGV4T2Zmc2V0LCBkZXB0aDIsIGRlcHRoMSArIDEsXG5cdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdClcblx0XHQpO1xuXG5cdFx0X2JveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggbmV3Qm94ICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdC8vIGlmIG5laXRoZXIgYXJlIGxlYXZlcyB0aGVuIHdlIHNob3VsZCBzd2FwIGlmIG9uZSBvZiB0aGUgY2hpbGRyZW4gZG9lcyBub3Rcblx0XHQvLyBpbnRlcnNlY3Qgd2l0aCB0aGUgY3VycmVudCBib3VuZHNcblxuXHRcdC8vIGdldCB0aGUgY2hpbGQgYm91bmRzIHRvIGNoZWNrXG5cdFx0Y29uc3QgY2wyID0gTEVGVF9OT0RFKCBub2RlMkluZGV4MzIgKTtcblx0XHRjb25zdCBjcjIgPSBSSUdIVF9OT0RFKCBub2RlMkluZGV4MzIsIHVpbnQzMkFycmF5MiApO1xuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMiApLCBmbG9hdDMyQXJyYXkyLCBfbGVmdEJveDIgKTtcblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjcjIgKSwgZmxvYXQzMkFycmF5MiwgX3JpZ2h0Qm94MiApO1xuXG5cdFx0Y29uc3QgbGVmdEludGVyc2VjdHMgPSBjdXJyQm94LmludGVyc2VjdHNCb3goIF9sZWZ0Qm94MiApO1xuXHRcdGNvbnN0IHJpZ2h0SW50ZXJzZWN0cyA9IGN1cnJCb3guaW50ZXJzZWN0c0JveCggX3JpZ2h0Qm94MiApO1xuXHRcdGlmICggbGVmdEludGVyc2VjdHMgJiYgcmlnaHRJbnRlcnNlY3RzICkge1xuXG5cdFx0XHQvLyBjb250aW51ZSB0byB0cmF2ZXJzZSBib3RoIGNoaWxkcmVuIGlmIHRoZXkgYm90aCBpbnRlcnNlY3Rcblx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0bm9kZTFJbmRleDMyLCBjbDIsIG1hdHJpeDJ0bzEsIG1hdHJpeDF0bzIsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRub2RlMUluZGV4T2Zmc2V0LCBub2RlMkluZGV4T2Zmc2V0LCBkZXB0aDEsIGRlcHRoMiArIDEsXG5cdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0KSB8fCBfdHJhdmVyc2UoXG5cdFx0XHRcdG5vZGUxSW5kZXgzMiwgY3IyLCBtYXRyaXgydG8xLCBtYXRyaXgxdG8yLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRjdXJyQm94LCByZXZlcnNlZCxcblx0XHRcdCk7XG5cblx0XHR9IGVsc2UgaWYgKCBsZWZ0SW50ZXJzZWN0cyApIHtcblxuXHRcdFx0aWYgKCBpc0xlYWYxICkge1xuXG5cdFx0XHRcdC8vIGlmIHRoZSBjdXJyZW50IGJveCBpcyBhIGxlYWYgdGhlbiBqdXN0IGNvbnRpbnVlXG5cdFx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0XHRub2RlMUluZGV4MzIsIGNsMiwgbWF0cml4MnRvMSwgbWF0cml4MXRvMiwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0XHQpO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdC8vIFNXQVBcblx0XHRcdFx0Ly8gaWYgb25seSBvbmUgYm94IGludGVyc2VjdHMgdGhlbiB3ZSBoYXZlIHRvIHN3YXAgdG8gdGhlIG90aGVyIGJ2aCB0byBjb250aW51ZVxuXHRcdFx0XHRjb25zdCBuZXdCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRcdFx0bmV3Qm94LmNvcHkoIF9sZWZ0Qm94MiApLmFwcGx5TWF0cml4NCggbWF0cml4MnRvMSApO1xuXG5cdFx0XHRcdGNvbnN0IGNsMSA9IExFRlRfTk9ERSggbm9kZTFJbmRleDMyICk7XG5cdFx0XHRcdGNvbnN0IGNyMSA9IFJJR0hUX05PREUoIG5vZGUxSW5kZXgzMiwgdWludDMyQXJyYXkxICk7XG5cdFx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNsMSApLCBmbG9hdDMyQXJyYXkxLCBfbGVmdEJveDEgKTtcblx0XHRcdFx0YXJyYXlUb0JveCggQk9VTkRJTkdfREFUQV9JTkRFWCggY3IxICksIGZsb2F0MzJBcnJheTEsIF9yaWdodEJveDEgKTtcblxuXHRcdFx0XHQvLyBwcmVjb21wdXRlIHRoZSBpbnRlcnNlY3Rpb25zIG90aGVyd2lzZSB0aGUgZ2xvYmFsIGJveGVzIHdpbGwgYmUgbW9kaWZpZWQgZHVyaW5nIHRyYXZlcnNhbFxuXHRcdFx0XHRjb25zdCBpbnRlcnNlY3RDbDEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX2xlZnRCb3gxICk7XG5cdFx0XHRcdGNvbnN0IGludGVyc2VjdENyMSA9IG5ld0JveC5pbnRlcnNlY3RzQm94KCBfcmlnaHRCb3gxICk7XG5cdFx0XHRcdHJlc3VsdCA9IChcblx0XHRcdFx0XHRpbnRlcnNlY3RDbDEgJiYgX3RyYXZlcnNlKFxuXHRcdFx0XHRcdFx0Y2wyLCBjbDEsIG1hdHJpeDF0bzIsIG1hdHJpeDJ0bzEsIGludGVyc2VjdHNSYW5nZXNGdW5jLFxuXHRcdFx0XHRcdFx0bm9kZTJJbmRleE9mZnNldCwgbm9kZTFJbmRleE9mZnNldCwgZGVwdGgyLCBkZXB0aDEgKyAxLFxuXHRcdFx0XHRcdFx0bmV3Qm94LCAhIHJldmVyc2VkLFxuXHRcdFx0XHRcdClcblx0XHRcdFx0KSB8fCAoXG5cdFx0XHRcdFx0aW50ZXJzZWN0Q3IxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0XHRcdGNsMiwgY3IxLCBtYXRyaXgxdG8yLCBtYXRyaXgydG8xLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdFx0XHQpXG5cdFx0XHRcdCk7XG5cblx0XHRcdFx0X2JveFBvb2wucmVsZWFzZVByaW1pdGl2ZSggbmV3Qm94ICk7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSBpZiAoIHJpZ2h0SW50ZXJzZWN0cyApIHtcblxuXHRcdFx0aWYgKCBpc0xlYWYxICkge1xuXG5cdFx0XHRcdC8vIGlmIHRoZSBjdXJyZW50IGJveCBpcyBhIGxlYWYgdGhlbiBqdXN0IGNvbnRpbnVlXG5cdFx0XHRcdHJlc3VsdCA9IF90cmF2ZXJzZShcblx0XHRcdFx0XHRub2RlMUluZGV4MzIsIGNyMiwgbWF0cml4MnRvMSwgbWF0cml4MXRvMiwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0bm9kZTFJbmRleE9mZnNldCwgbm9kZTJJbmRleE9mZnNldCwgZGVwdGgxLCBkZXB0aDIgKyAxLFxuXHRcdFx0XHRcdGN1cnJCb3gsIHJldmVyc2VkLFxuXHRcdFx0XHQpO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdC8vIFNXQVBcblx0XHRcdFx0Ly8gaWYgb25seSBvbmUgYm94IGludGVyc2VjdHMgdGhlbiB3ZSBoYXZlIHRvIHN3YXAgdG8gdGhlIG90aGVyIGJ2aCB0byBjb250aW51ZVxuXHRcdFx0XHRjb25zdCBuZXdCb3ggPSBfYm94UG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRcdFx0bmV3Qm94LmNvcHkoIF9yaWdodEJveDIgKS5hcHBseU1hdHJpeDQoIG1hdHJpeDJ0bzEgKTtcblxuXHRcdFx0XHRjb25zdCBjbDEgPSBMRUZUX05PREUoIG5vZGUxSW5kZXgzMiApO1xuXHRcdFx0XHRjb25zdCBjcjEgPSBSSUdIVF9OT0RFKCBub2RlMUluZGV4MzIsIHVpbnQzMkFycmF5MSApO1xuXHRcdFx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBjbDEgKSwgZmxvYXQzMkFycmF5MSwgX2xlZnRCb3gxICk7XG5cdFx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGNyMSApLCBmbG9hdDMyQXJyYXkxLCBfcmlnaHRCb3gxICk7XG5cblx0XHRcdFx0Ly8gcHJlY29tcHV0ZSB0aGUgaW50ZXJzZWN0aW9ucyBvdGhlcndpc2UgdGhlIGdsb2JhbCBib3hlcyB3aWxsIGJlIG1vZGlmaWVkIGR1cmluZyB0cmF2ZXJzYWxcblx0XHRcdFx0Y29uc3QgaW50ZXJzZWN0Q2wxID0gbmV3Qm94LmludGVyc2VjdHNCb3goIF9sZWZ0Qm94MSApO1xuXHRcdFx0XHRjb25zdCBpbnRlcnNlY3RDcjEgPSBuZXdCb3guaW50ZXJzZWN0c0JveCggX3JpZ2h0Qm94MSApO1xuXHRcdFx0XHRyZXN1bHQgPSAoXG5cdFx0XHRcdFx0aW50ZXJzZWN0Q2wxICYmIF90cmF2ZXJzZShcblx0XHRcdFx0XHRcdGNyMiwgY2wxLCBtYXRyaXgxdG8yLCBtYXRyaXgydG8xLCBpbnRlcnNlY3RzUmFuZ2VzRnVuYyxcblx0XHRcdFx0XHRcdG5vZGUySW5kZXhPZmZzZXQsIG5vZGUxSW5kZXhPZmZzZXQsIGRlcHRoMiwgZGVwdGgxICsgMSxcblx0XHRcdFx0XHRcdG5ld0JveCwgISByZXZlcnNlZCxcblx0XHRcdFx0XHQpXG5cdFx0XHRcdCkgfHwgKFxuXHRcdFx0XHRcdGludGVyc2VjdENyMSAmJiBfdHJhdmVyc2UoXG5cdFx0XHRcdFx0XHRjcjIsIGNyMSwgbWF0cml4MXRvMiwgbWF0cml4MnRvMSwgaW50ZXJzZWN0c1Jhbmdlc0Z1bmMsXG5cdFx0XHRcdFx0XHRub2RlMkluZGV4T2Zmc2V0LCBub2RlMUluZGV4T2Zmc2V0LCBkZXB0aDIsIGRlcHRoMSArIDEsXG5cdFx0XHRcdFx0XHRuZXdCb3gsICEgcmV2ZXJzZWQsXG5cdFx0XHRcdFx0KVxuXHRcdFx0XHQpO1xuXG5cdFx0XHRcdF9ib3hQb29sLnJlbGVhc2VQcmltaXRpdmUoIG5ld0JveCApO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiByZXN1bHQ7XG5cbn1cblxuIiwgImltcG9ydCB7IENPVU5ULCBJU19MRUFGLCBMRUZUX05PREUsIE9GRlNFVCwgUklHSFRfTk9ERSwgU1BMSVRfQVhJUyB9IGZyb20gJy4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuZXhwb3J0IGNvbnN0IEJWSFRyYXZlcnNhbEhlbHBlciA9IG5ldyAoIGNsYXNzIHtcblxuXHRjb25zdHJ1Y3RvcigpIHtcblxuXHRcdGxldCBidWZmZXIgPSBudWxsO1xuXHRcdGxldCB1aW50MzJBcnJheSA9IG51bGw7XG5cdFx0bGV0IHVpbnQxNkFycmF5ID0gbnVsbDtcblx0XHRsZXQgdHJhdmVyc2luZyA9IGZhbHNlO1xuXG5cdFx0dGhpcy5yb290ID0gbnVsbDtcblx0XHR0aGlzLmJ1ZmZlciA9IG51bGw7XG5cdFx0dGhpcy51aW50MzJBcnJheSA9IG51bGw7XG5cdFx0dGhpcy51aW50MTZBcnJheSA9IG51bGw7XG5cblx0XHR0aGlzLnNldEJWSCA9ICggYnZoLCByb290ICkgPT4ge1xuXG5cdFx0XHRpZiAoIHRyYXZlcnNpbmcgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIVHJhdmVyc2FsSGVscGVyOiBjYW5ub3QgY2FsbCBzZXRCVkggZHVyaW5nIGFuIGFjdGl2ZSB0cmF2ZXJzYWwuJyApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHRoaXMucm9vdCA9IHJvb3Q7XG5cdFx0XHR0aGlzLmJ1ZmZlciA9IGJ1ZmZlciA9IGJ2aC5fcm9vdHNbIHJvb3QgXTtcblx0XHRcdHRoaXMudWludDE2QXJyYXkgPSB1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0XHR0aGlzLnVpbnQzMkFycmF5ID0gdWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXG5cdFx0fTtcblxuXHRcdHRoaXMucmVzZXQgPSAoKSA9PiB7XG5cblx0XHRcdHRoaXMucm9vdCA9IG51bGw7XG5cdFx0XHR0aGlzLmJ1ZmZlciA9IGJ1ZmZlciA9IG51bGw7XG5cdFx0XHR0aGlzLnVpbnQxNkFycmF5ID0gdWludDE2QXJyYXkgPSBudWxsO1xuXHRcdFx0dGhpcy51aW50MzJBcnJheSA9IHVpbnQzMkFycmF5ID0gbnVsbDtcblxuXHRcdH07XG5cblx0XHR0aGlzLmdldFJhbmdlU3RhcnQgPSBub2RlMzJJbmRleCA9PiB7XG5cblx0XHRcdGxldCBub2RlMTZJbmRleCA9IG5vZGUzMkluZGV4ICogMjtcblx0XHRcdHdoaWxlICggISBJU19MRUFGKCBub2RlMTZJbmRleCwgdWludDE2QXJyYXkgKSApIHtcblxuXHRcdFx0XHRub2RlMzJJbmRleCA9IExFRlRfTk9ERSggbm9kZTMySW5kZXggKTtcblx0XHRcdFx0bm9kZTE2SW5kZXggPSBub2RlMzJJbmRleCAqIDI7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIE9GRlNFVCggbm9kZTMySW5kZXgsIHVpbnQzMkFycmF5ICk7XG5cblx0XHR9O1xuXG5cdFx0dGhpcy5nZXRSYW5nZUVuZCA9IG5vZGUzMkluZGV4ID0+IHtcblxuXHRcdFx0bGV0IG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXHRcdFx0d2hpbGUgKCAhIElTX0xFQUYoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRcdG5vZGUzMkluZGV4ID0gUklHSFRfTk9ERSggbm9kZTMySW5kZXgsIHVpbnQzMkFycmF5ICk7XG5cdFx0XHRcdG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiBPRkZTRVQoIG5vZGUzMkluZGV4LCB1aW50MzJBcnJheSApICsgQ09VTlQoIG5vZGUxNkluZGV4LCB1aW50MTZBcnJheSApO1xuXG5cdFx0fTtcblxuXHRcdC8vIGludGVybmFsIHJlY3Vyc2l2ZSB3YWxrIC0gdGhlIHB1YmxpYyBcInRyYXZlcnNlQnVmZmVyXCIgd3JhcHMgdGhpcyB3aXRoIHRoZSByZS1lbnRyYW5jeSBndWFyZFxuXHRcdGNvbnN0IHdhbGsgPSAoIGNhbGxiYWNrLCBub2RlMzJJbmRleCwgZGVwdGggKSA9PiB7XG5cblx0XHRcdGNvbnN0IG5vZGUxNkluZGV4ID0gbm9kZTMySW5kZXggKiAyO1xuXHRcdFx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZTE2SW5kZXgsIHVpbnQxNkFycmF5ICk7XG5cdFx0XHRjb25zdCBzdG9wVHJhdmVyc2FsID0gY2FsbGJhY2soIGRlcHRoLCBpc0xlYWYsIG5vZGUzMkluZGV4ICk7XG5cdFx0XHRpZiAoICEgc3RvcFRyYXZlcnNhbCAmJiAhIGlzTGVhZiApIHtcblxuXHRcdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlMzJJbmRleCApO1xuXHRcdFx0XHRjb25zdCByaWdodCA9IFJJR0hUX05PREUoIG5vZGUzMkluZGV4LCB1aW50MzJBcnJheSApO1xuXHRcdFx0XHR3YWxrKCBjYWxsYmFjaywgbGVmdCwgZGVwdGggKyAxICk7XG5cdFx0XHRcdHdhbGsoIGNhbGxiYWNrLCByaWdodCwgZGVwdGggKyAxICk7XG5cblx0XHRcdH1cblxuXHRcdH07XG5cblx0XHR0aGlzLnRyYXZlcnNlQnVmZmVyID0gY2FsbGJhY2sgPT4ge1xuXG5cdFx0XHRpZiAoIHRyYXZlcnNpbmcgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIVHJhdmVyc2FsSGVscGVyOiBjYW5ub3Qgc3RhcnQgYSB0cmF2ZXJzYWwgZHVyaW5nIGFuIGFjdGl2ZSB0cmF2ZXJzYWwuJyApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHRyYXZlcnNpbmcgPSB0cnVlO1xuXHRcdFx0dHJ5IHtcblxuXHRcdFx0XHR3YWxrKCBjYWxsYmFjaywgMCwgMCApO1xuXG5cdFx0XHR9IGZpbmFsbHkge1xuXG5cdFx0XHRcdHRyYXZlcnNpbmcgPSBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fTtcblxuXHRcdHRoaXMudHJhdmVyc2UgPSBjYWxsYmFjayA9PiB7XG5cblx0XHRcdHRoaXMudHJhdmVyc2VCdWZmZXIoICggZGVwdGgsIGlzTGVhZiwgbm9kZTMySW5kZXggKSA9PiB7XG5cblx0XHRcdFx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IG5vZGUzMkluZGV4ICogMjtcblx0XHRcdFx0XHRjb25zdCBvZmZzZXQgPSB1aW50MzJBcnJheVsgbm9kZTMySW5kZXggKyA2IF07XG5cdFx0XHRcdFx0Y29uc3QgY291bnQgPSB1aW50MTZBcnJheVsgbm9kZTE2SW5kZXggKyAxNCBdO1xuXHRcdFx0XHRcdHJldHVybiBjYWxsYmFjayggZGVwdGgsIGlzTGVhZiwgbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyLCBub2RlMzJJbmRleCAqIDQsIDYgKSwgb2Zmc2V0LCBjb3VudCApO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRjb25zdCBzcGxpdEF4aXMgPSBTUExJVF9BWElTKCBub2RlMzJJbmRleCwgdWludDMyQXJyYXkgKTtcblx0XHRcdFx0XHRyZXR1cm4gY2FsbGJhY2soIGRlcHRoLCBpc0xlYWYsIG5ldyBGbG9hdDMyQXJyYXkoIGJ1ZmZlciwgbm9kZTMySW5kZXggKiA0LCA2ICksIHNwbGl0QXhpcyApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSApO1xuXG5cdFx0fTtcblxuXHR9XG5cbn0gKSgpO1xuIiwgIi8qKiBAaW1wb3J0IHsgQnVmZmVyR2VvbWV0cnkgfSBmcm9tICd0aHJlZScgKi9cbmltcG9ydCB7IEJveDMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBTS0lQX0dFTkVSQVRJT04sIERFRkFVTFRfT1BUSU9OUyB9IGZyb20gJy4vQ29uc3RhbnRzLmpzJztcbmltcG9ydCB7IGlzU2hhcmVkQXJyYXlCdWZmZXJTdXBwb3J0ZWQgfSBmcm9tICcuLi91dGlscy9CdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBlbnN1cmVJbmRleCwgZ2V0Um9vdFByaW1pdGl2ZVJhbmdlcyB9IGZyb20gJy4vYnVpbGQvZ2VvbWV0cnlVdGlscy5qcyc7XG5pbXBvcnQgeyBCVkggfSBmcm9tICcuL0JWSC5qcyc7XG5cbi8vIGNvbnN0cnVjdCBhIG5ldyBidWZmZXIgdGhhdCBwb2ludHMgdG8gdGhlIHNldCBvZiB0cmlhbmdsZXMgcmVwcmVzZW50ZWQgYnkgdGhlIGdpdmVuIHJhbmdlc1xuZXhwb3J0IGZ1bmN0aW9uIGdlbmVyYXRlSW5kaXJlY3RCdWZmZXIoIHJhbmdlcywgdXNlU2hhcmVkQXJyYXlCdWZmZXIgKSB7XG5cblx0Y29uc3QgbGFzdFJhbmdlID0gcmFuZ2VzWyByYW5nZXMubGVuZ3RoIC0gMSBdO1xuXHRjb25zdCB1c2VVaW50MzIgPSBsYXN0UmFuZ2Uub2Zmc2V0ICsgbGFzdFJhbmdlLmNvdW50ID4gMiAqKiAxNjtcblxuXHQvLyB1c2UgZ2V0Um9vdEluZGV4UmFuZ2VzIHdoaWNoIGV4Y2x1ZGVzIGdhcHNcblx0Y29uc3QgbGVuZ3RoID0gcmFuZ2VzLnJlZHVjZSggKCBhY2MsIHZhbCApID0+IGFjYyArIHZhbC5jb3VudCwgMCApO1xuXHRjb25zdCBieXRlQ291bnQgPSB1c2VVaW50MzIgPyA0IDogMjtcblx0Y29uc3QgYnVmZmVyID0gdXNlU2hhcmVkQXJyYXlCdWZmZXIgPyBuZXcgU2hhcmVkQXJyYXlCdWZmZXIoIGxlbmd0aCAqIGJ5dGVDb3VudCApIDogbmV3IEFycmF5QnVmZmVyKCBsZW5ndGggKiBieXRlQ291bnQgKTtcblx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB1c2VVaW50MzIgPyBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApIDogbmV3IFVpbnQxNkFycmF5KCBidWZmZXIgKTtcblxuXHQvLyBjb25zdHJ1Y3QgYSBjb21wYWN0IGZvcm0gb2YgdGhlIHRyaWFuZ2xlcyBpbiB0aGVzZSByYW5nZXNcblx0bGV0IGluZGV4ID0gMDtcblx0Zm9yICggbGV0IHIgPSAwOyByIDwgcmFuZ2VzLmxlbmd0aDsgciArKyApIHtcblxuXHRcdGNvbnN0IHsgb2Zmc2V0LCBjb3VudCB9ID0gcmFuZ2VzWyByIF07XG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgY291bnQ7IGkgKysgKSB7XG5cblx0XHRcdGluZGlyZWN0QnVmZmVyWyBpbmRleCArIGkgXSA9IG9mZnNldCArIGk7XG5cblx0XHR9XG5cblx0XHRpbmRleCArPSBjb3VudDtcblxuXHR9XG5cblx0cmV0dXJuIGluZGlyZWN0QnVmZmVyO1xuXG59XG5cbi8qKlxuICogQWJzdHJhY3QgYmFzZSBjbGFzcyBmb3IgZ2VvbWV0cnktYmFja2VkIEJWSCBpbXBsZW1lbnRhdGlvbnMuIEhhbmRsZXMgZ2VvbWV0cnlcbiAqIGluZGV4aW5nLCBpbmRpcmVjdCBtb2RlLCBhbmQgYm91bmRpbmcgYm94IGluaXRpYWxpemF0aW9uLiBTdWJjbGFzc2VzIGltcGxlbWVudFxuICogcHJpbWl0aXZlLXNwZWNpZmljIGJvdW5kcyBjb21wdXRhdGlvbiBhbmQgcmF5Y2FzdGluZyB2aWEgYHdyaXRlUHJpbWl0aXZlQm91bmRzYFxuICogYW5kIGByYXljYXN0T2JqZWN0M0RgLlxuICpcbiAqIEBwYXJhbSB7QnVmZmVyR2VvbWV0cnl9IGdlb21ldHJ5XG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcGFyYW0ge251bWJlcn0gW29wdGlvbnMuc3RyYXRlZ3k9Q0VOVEVSXSAtIFNwbGl0IHN0cmF0ZWd5OiBgQ0VOVEVSYCwgYEFWRVJBR0VgLCBvciBgU0FIYC5cbiAqIEBwYXJhbSB7bnVtYmVyfSBbb3B0aW9ucy5tYXhEZXB0aD00MF0gLSBNYXhpbXVtIHRyZWUgZGVwdGguIE5vdGUgdGhhdCB0aGlzIGNhbiBjYXVzZSB0aGUgdGFyZ2V0IGxlYWYgc2l6ZSB0byBub3RcbiAqIGJlIG1ldCBpZiB0aGUgdHJlZSBpcyB0cnVuY2F0ZWQuXG4gKiBAcGFyYW0ge251bWJlcn0gW29wdGlvbnMudGFyZ2V0TGVhZlNpemU9MTBdIC0gVGhlIHRhcmdldCBudW1iZXIgb2YgcHJpbWl0aXZlcyBwZXIgbGVhZiBub2RlLiBOb3RlIHRoYXQgdGhpcyBpc1xuICogYSBzb2Z0IGxpbWl0IGFuZCBnZW5lcmF0aW9uIHN0cmF0ZWdpZXMgbGlrZSBTQUggd2lsbCB0ZXJtaW5hdGUgZWFybHkgaWYgdGhlIGhldXJpc3RpYyBkZXRlcm1pbmVzLlxuICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5zZXRCb3VuZGluZ0JveD10cnVlXSAtIFNldCBgZ2VvbWV0cnkuYm91bmRpbmdCb3hgIGlmIG5vdCBhbHJlYWR5IHByZXNlbnQuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyPWZhbHNlXSAtIFVzZSBgU2hhcmVkQXJyYXlCdWZmZXJgIGZvciBCVkggcm9vdCBidWZmZXJzLlxuICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5pbmRpcmVjdD1mYWxzZV0gLSBCdWlsZCB1c2luZyBhbiBpbmRpcmVjdCBidWZmZXIsIGxlYXZpbmcgdGhlIG9yaWdpbmFsIGluZGV4IHVubW9kaWZpZWQuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtvcHRpb25zLnZlcmJvc2U9dHJ1ZV0gLSBMb2cgYnVpbGQgcHJvZ3Jlc3MgdG8gdGhlIGNvbnNvbGUuXG4gKiBAcGFyYW0ge0Z1bmN0aW9ufG51bGx9IFtvcHRpb25zLm9uUHJvZ3Jlc3M9bnVsbF0gLSBDYWxsZWQgd2l0aCBhIHByb2dyZXNzIHZhbHVlIGluIFswLCAxXSBkdXJpbmcgYnVpbGQuXG4gKiBAcGFyYW0ge09iamVjdHxudWxsfSBbb3B0aW9ucy5yYW5nZT1udWxsXSAtIFJlc3RyaWN0IHRoZSBCVkggdG8gYSBzcGVjaWZpYyBnZW9tZXRyeSBncm91cCByYW5nZS5cbiAqIEBleHRlbmRzIEJWSFxuICovXG5leHBvcnQgY2xhc3MgR2VvbWV0cnlCVkggZXh0ZW5kcyBCVkgge1xuXG5cdC8qKlxuXHQgKiBXaGV0aGVyIHRoZSBCVkggd2FzIGJ1aWx0IGluIGluZGlyZWN0IG1vZGUuXG5cdCAqIEB0eXBlIHtib29sZWFufVxuXHQgKiBAcmVhZG9ubHlcblx0ICovXG5cdGdldCBpbmRpcmVjdCgpIHtcblxuXHRcdHJldHVybiAhICEgdGhpcy5faW5kaXJlY3RCdWZmZXI7XG5cblx0fVxuXG5cdGdldCBwcmltaXRpdmVTdHJpZGUoKSB7XG5cblx0XHRyZXR1cm4gbnVsbDtcblxuXHR9XG5cblx0Z2V0IHByaW1pdGl2ZUJ1ZmZlclN0cmlkZSgpIHtcblxuXHRcdHJldHVybiB0aGlzLmluZGlyZWN0ID8gMSA6IHRoaXMucHJpbWl0aXZlU3RyaWRlO1xuXG5cdH1cblx0c2V0IHByaW1pdGl2ZUJ1ZmZlclN0cmlkZSggdiApIHt9XG5cblx0Z2V0IHByaW1pdGl2ZUJ1ZmZlcigpIHtcblxuXHRcdHJldHVybiB0aGlzLmluZGlyZWN0ID8gdGhpcy5faW5kaXJlY3RCdWZmZXIgOiB0aGlzLmdlb21ldHJ5LmluZGV4LmFycmF5O1xuXG5cdH1cblx0c2V0IHByaW1pdGl2ZUJ1ZmZlciggdiApIHt9XG5cblx0Y29uc3RydWN0b3IoIGdlb21ldHJ5LCBvcHRpb25zID0ge30gKSB7XG5cblx0XHRpZiAoICEgZ2VvbWV0cnkuaXNCdWZmZXJHZW9tZXRyeSApIHtcblxuXHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBPbmx5IEJ1ZmZlckdlb21ldHJpZXMgYXJlIHN1cHBvcnRlZC4nICk7XG5cblx0XHR9IGVsc2UgaWYgKCBnZW9tZXRyeS5pbmRleCAmJiBnZW9tZXRyeS5pbmRleC5pc0ludGVybGVhdmVkQnVmZmVyQXR0cmlidXRlICkge1xuXG5cdFx0XHR0aHJvdyBuZXcgRXJyb3IoICdCVkg6IEludGVybGVhdmVkQnVmZmVyQXR0cmlidXRlIGlzIG5vdCBzdXBwb3J0ZWQgZm9yIHRoZSBpbmRleCBhdHRyaWJ1dGUuJyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyICYmICEgaXNTaGFyZWRBcnJheUJ1ZmZlclN1cHBvcnRlZCgpICkge1xuXG5cdFx0XHR0aHJvdyBuZXcgRXJyb3IoICdCVkg6IFNoYXJlZEFycmF5QnVmZmVyIGlzIG5vdCBhdmFpbGFibGUuJyApO1xuXG5cdFx0fVxuXG5cdFx0c3VwZXIoKTtcblxuXHRcdC8vIHJldGFpbiByZWZlcmVuY2VzIHRvIHRoZSBnZW9tZXRyeSBzbyB3ZSBjYW4gdXNlIHRoZW0gaXQgd2l0aG91dCBoYXZpbmcgdG9cblx0XHQvLyB0YWtlIGEgZ2VvbWV0cnkgcmVmZXJlbmNlIGluIGV2ZXJ5IGZ1bmN0aW9uLlxuXG5cdFx0LyoqXG5cdFx0ICogVGhlIGdlb21ldHJ5IHRoaXMgQlZIIHdhcyBidWlsdCBmcm9tLlxuXHRcdCAqIEB0eXBlIHtCdWZmZXJHZW9tZXRyeX1cblx0XHQgKiBAcmVhZG9ubHlcblx0XHQgKi9cblx0XHR0aGlzLmdlb21ldHJ5ID0gZ2VvbWV0cnk7XG5cdFx0dGhpcy5yZXNvbHZlUHJpbWl0aXZlSW5kZXggPSBvcHRpb25zLmluZGlyZWN0ID8gaSA9PiB0aGlzLl9pbmRpcmVjdEJ1ZmZlclsgaSBdIDogaSA9PiBpO1xuXHRcdHRoaXMucHJpbWl0aXZlQnVmZmVyID0gbnVsbDtcblx0XHR0aGlzLnByaW1pdGl2ZUJ1ZmZlclN0cmlkZSA9IG51bGw7XG5cdFx0dGhpcy5faW5kaXJlY3RCdWZmZXIgPSBudWxsO1xuXG5cdFx0b3B0aW9ucyA9IHtcblx0XHRcdC4uLkRFRkFVTFRfT1BUSU9OUyxcblx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0fTtcblxuXHRcdC8vIGJ1aWxkIHRoZSBCVkggdW5sZXNzIHdlJ3JlIGRlc2VyaWFsaXppbmdcblx0XHRpZiAoICEgb3B0aW9uc1sgU0tJUF9HRU5FUkFUSU9OIF0gKSB7XG5cblx0XHRcdHRoaXMuaW5pdCggb3B0aW9ucyApO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRpbml0KCBvcHRpb25zICkge1xuXG5cdFx0Y29uc3QgeyBnZW9tZXRyeSwgcHJpbWl0aXZlU3RyaWRlIH0gPSB0aGlzO1xuXG5cdFx0aWYgKCBvcHRpb25zLmluZGlyZWN0ICkge1xuXG5cdFx0XHQvLyBjb25zdHJ1Y3QgYW4gYnVmZmVyIHRoYXQgaXMgaW5kaXJlY3RseSBzb3J0cyB0aGUgdHJpYW5nbGVzIHVzZWQgZm9yIHRoZSBCVkhcblx0XHRcdGNvbnN0IHJhbmdlcyA9IGdldFJvb3RQcmltaXRpdmVSYW5nZXMoIGdlb21ldHJ5LCBvcHRpb25zLnJhbmdlLCBwcmltaXRpdmVTdHJpZGUgKTtcblx0XHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gZ2VuZXJhdGVJbmRpcmVjdEJ1ZmZlciggcmFuZ2VzLCBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyICk7XG5cdFx0XHR0aGlzLl9pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0ZW5zdXJlSW5kZXgoIGdlb21ldHJ5LCBvcHRpb25zICk7XG5cblx0XHR9XG5cblx0XHRzdXBlci5pbml0KCBvcHRpb25zICk7XG5cblx0XHRpZiAoICEgZ2VvbWV0cnkuYm91bmRpbmdCb3ggJiYgb3B0aW9ucy5zZXRCb3VuZGluZ0JveCApIHtcblxuXHRcdFx0Z2VvbWV0cnkuYm91bmRpbmdCb3ggPSB0aGlzLmdldEJvdW5kaW5nQm94KCBuZXcgQm94MygpICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdC8vIEFic3RyYWN0IG1ldGhvZHMgdG8gYmUgaW1wbGVtZW50ZWQgYnkgc3ViY2xhc3Nlc1xuXHRnZXRSb290UmFuZ2VzKCByYW5nZSApIHtcblxuXHRcdC8vIFRPRE86IGNhbiB3ZSBhdm9pZCBwYXNzaW5nIG9wdGlvbnMgaW4gaGVyZVxuXHRcdGlmICggdGhpcy5pbmRpcmVjdCApIHtcblxuXHRcdFx0cmV0dXJuIFsgeyBvZmZzZXQ6IDAsIGNvdW50OiB0aGlzLl9pbmRpcmVjdEJ1ZmZlci5sZW5ndGggfSBdO1xuXG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gZ2V0Um9vdFByaW1pdGl2ZVJhbmdlcyggdGhpcy5nZW9tZXRyeSwgcmFuZ2UsIHRoaXMucHJpbWl0aXZlU3RyaWRlICk7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJheWNhc3RPYmplY3QzRCggLyogb2JqZWN0LCByYXljYXN0ZXIsIGludGVyc2VjdHMgPSBbXSAqLyApIHtcblxuXHRcdHRocm93IG5ldyBFcnJvciggJ0JWSDogcmF5Y2FzdE9iamVjdDNEKCkgbm90IGltcGxlbWVudGVkJyApO1xuXG5cdH1cblxufVxuIiwgImV4cG9ydCBmdW5jdGlvbiBpc1NoYXJlZEFycmF5QnVmZmVyU3VwcG9ydGVkKCkge1xuXG5cdHJldHVybiB0eXBlb2YgU2hhcmVkQXJyYXlCdWZmZXIgIT09ICd1bmRlZmluZWQnO1xuXG59XG5cbmV4cG9ydCBmdW5jdGlvbiBjb252ZXJ0VG9CdWZmZXJUeXBlKCBhcnJheSwgQnVmZmVyQ29uc3RydWN0b3IgKSB7XG5cblx0aWYgKCBhcnJheSA9PT0gbnVsbCApIHtcblxuXHRcdHJldHVybiBhcnJheTtcblxuXHR9IGVsc2UgaWYgKCBhcnJheS5idWZmZXIgKSB7XG5cblx0XHRjb25zdCBidWZmZXIgPSBhcnJheS5idWZmZXI7XG5cdFx0aWYgKCBidWZmZXIuY29uc3RydWN0b3IgPT09IEJ1ZmZlckNvbnN0cnVjdG9yICkge1xuXG5cdFx0XHRyZXR1cm4gYXJyYXk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBBcnJheUNvbnN0cnVjdG9yID0gYXJyYXkuY29uc3RydWN0b3I7XG5cdFx0Y29uc3QgcmVzdWx0ID0gbmV3IEFycmF5Q29uc3RydWN0b3IoIG5ldyBCdWZmZXJDb25zdHJ1Y3RvciggYnVmZmVyLmJ5dGVMZW5ndGggKSApO1xuXHRcdHJlc3VsdC5zZXQoIGFycmF5ICk7XG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0aWYgKCBhcnJheS5jb25zdHJ1Y3RvciA9PT0gQnVmZmVyQ29uc3RydWN0b3IgKSB7XG5cblx0XHRcdHJldHVybiBhcnJheTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHJlc3VsdCA9IG5ldyBCdWZmZXJDb25zdHJ1Y3RvciggYXJyYXkuYnl0ZUxlbmd0aCApO1xuXHRcdG5ldyBVaW50OEFycmF5KCByZXN1bHQgKS5zZXQoIG5ldyBVaW50OEFycmF5KCBhcnJheSApICk7XG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cbn1cbiIsICJpbXBvcnQgeyBCdWZmZXJBdHRyaWJ1dGUgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBmdW5jdGlvbiBnZXRWZXJ0ZXhDb3VudCggZ2VvICkge1xuXG5cdHJldHVybiBnZW8uaW5kZXggPyBnZW8uaW5kZXguY291bnQgOiBnZW8uYXR0cmlidXRlcy5wb3NpdGlvbi5jb3VudDtcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0VHJpQ291bnQoIGdlbyApIHtcblxuXHRyZXR1cm4gZ2V0VmVydGV4Q291bnQoIGdlbyApIC8gMztcblxufVxuXG5leHBvcnQgZnVuY3Rpb24gZ2V0SW5kZXhBcnJheSggdmVydGV4Q291bnQsIEJ1ZmZlckNvbnN0cnVjdG9yID0gQXJyYXlCdWZmZXIgKSB7XG5cblx0aWYgKCB2ZXJ0ZXhDb3VudCA+IDY1NTM1ICkge1xuXG5cdFx0cmV0dXJuIG5ldyBVaW50MzJBcnJheSggbmV3IEJ1ZmZlckNvbnN0cnVjdG9yKCA0ICogdmVydGV4Q291bnQgKSApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRyZXR1cm4gbmV3IFVpbnQxNkFycmF5KCBuZXcgQnVmZmVyQ29uc3RydWN0b3IoIDIgKiB2ZXJ0ZXhDb3VudCApICk7XG5cblx0fVxuXG59XG5cbi8vIGVuc3VyZXMgdGhhdCBhbiBpbmRleCBpcyBwcmVzZW50IG9uIHRoZSBnZW9tZXRyeVxuZXhwb3J0IGZ1bmN0aW9uIGVuc3VyZUluZGV4KCBnZW8sIG9wdGlvbnMgKSB7XG5cblx0aWYgKCAhIGdlby5pbmRleCApIHtcblxuXHRcdGNvbnN0IHZlcnRleENvdW50ID0gZ2VvLmF0dHJpYnV0ZXMucG9zaXRpb24uY291bnQ7XG5cdFx0Y29uc3QgQnVmZmVyQ29uc3RydWN0b3IgPSBvcHRpb25zLnVzZVNoYXJlZEFycmF5QnVmZmVyID8gU2hhcmVkQXJyYXlCdWZmZXIgOiBBcnJheUJ1ZmZlcjtcblx0XHRjb25zdCBpbmRleCA9IGdldEluZGV4QXJyYXkoIHZlcnRleENvdW50LCBCdWZmZXJDb25zdHJ1Y3RvciApO1xuXHRcdGdlby5zZXRJbmRleCggbmV3IEJ1ZmZlckF0dHJpYnV0ZSggaW5kZXgsIDEgKSApO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgdmVydGV4Q291bnQ7IGkgKysgKSB7XG5cblx0XHRcdGluZGV4WyBpIF0gPSBpO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG4vLyBDb21wdXRlcyB0aGUgc2V0IG9mIHsgb2Zmc2V0LCBjb3VudCB9IHJhbmdlcyB3aGljaCBuZWVkIGluZGVwZW5kZW50IEJWSCByb290cy4gRWFjaFxuLy8gcmVnaW9uIGluIHRoZSBnZW9tZXRyeSBpbmRleCB0aGF0IGJlbG9uZ3MgdG8gYSBkaWZmZXJlbnQgc2V0IG9mIG1hdGVyaWFsIGdyb3VwcyByZXF1aXJlc1xuLy8gYSBzZXBhcmF0ZSBCVkggcm9vdCwgc28gdGhhdCB0cmlhbmdsZXMgaW5kaWNlcyBiZWxvbmdpbmcgdG8gb25lIGdyb3VwIG5ldmVyIGdldCBzd2FwcGVkXG4vLyB3aXRoIHRyaWFuZ2xlIGluZGljZXMgYmVsb25ncyB0byBhbm90aGVyIGdyb3VwLiBGb3IgZXhhbXBsZSwgaWYgdGhlIGdyb3VwcyB3ZXJlIGxpa2UgdGhpczpcbi8vXG4vLyBbLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLV1cbi8vIHxfX19fX19fX19fX19fX19fX198XG4vLyAgIGcwID0gWzAsIDIwXSAgfF9fX19fX19fX19fX19fX19fX19fX198fF9fX19fX19fX19fX19fX19fX19fX3xcbi8vICAgICAgICAgICAgICAgICAgICAgIGcxID0gWzE2LCA0MF0gICAgICAgICAgIGcyID0gWzQxLCA2MF1cbi8vXG4vLyB3ZSB3b3VsZCBuZWVkIGZvdXIgQlZIIHJvb3RzOiBbMCwgMTVdLCBbMTYsIDIwXSwgWzIxLCA0MF0sIFs0MSwgNjBdLlxuZnVuY3Rpb24gZ2V0RnVsbFByaW1pdGl2ZVJhbmdlKCBnZW8sIHJhbmdlLCBzdHJpZGUgKSB7XG5cblx0Y29uc3QgcHJpbWl0aXZlQ291bnQgPSBnZXRWZXJ0ZXhDb3VudCggZ2VvICkgLyBzdHJpZGU7XG5cdGNvbnN0IGRyYXdSYW5nZSA9IHJhbmdlID8gcmFuZ2UgOiBnZW8uZHJhd1JhbmdlO1xuXHRjb25zdCBzdGFydCA9IGRyYXdSYW5nZS5zdGFydCAvIHN0cmlkZTtcblx0Y29uc3QgZW5kID0gKCBkcmF3UmFuZ2Uuc3RhcnQgKyBkcmF3UmFuZ2UuY291bnQgKSAvIHN0cmlkZTtcblxuXHRjb25zdCBvZmZzZXQgPSBNYXRoLm1heCggMCwgc3RhcnQgKTtcblx0Y29uc3QgY291bnQgPSBNYXRoLm1pbiggcHJpbWl0aXZlQ291bnQsIGVuZCApIC0gb2Zmc2V0O1xuXHRyZXR1cm4ge1xuXHRcdG9mZnNldDogTWF0aC5mbG9vciggb2Zmc2V0ICksXG5cdFx0Y291bnQ6IE1hdGguZmxvb3IoIGNvdW50ICksXG5cdH07XG5cbn1cblxuZnVuY3Rpb24gZ2V0UHJpbWl0aXZlR3JvdXBSYW5nZXMoIGdlbywgc3RyaWRlICkge1xuXG5cdHJldHVybiBnZW8uZ3JvdXBzLm1hcCggZ3JvdXAgPT4gKCB7XG5cdFx0b2Zmc2V0OiBncm91cC5zdGFydCAvIHN0cmlkZSxcblx0XHRjb3VudDogZ3JvdXAuY291bnQgLyBzdHJpZGUsXG5cdH0gKSk7XG5cbn1cblxuLy8gRnVuY3Rpb24gdGhhdCBleHRyYWN0cyBhIHNldCBvZiBtdXR1YWxseSBleGNsdXNpdmUgcmFuZ2VzIHJlcHJlc2VudGluZyB0aGUgcHJpbWl0aXZlcyBiZWluZ1xuLy8gZHJhd24gYXMgZGV0ZXJtaW5lZCBieSB0aGUgZ2VvbWV0cnkgZ3JvdXBzLCBkcmF3IHJhbmdlLCBhbmQgdXNlciBzcGVjaWZpZWQgcmFuZ2VcbmV4cG9ydCBmdW5jdGlvbiBnZXRSb290UHJpbWl0aXZlUmFuZ2VzKCBnZW8sIHJhbmdlLCBzdHJpZGUgKSB7XG5cblx0Y29uc3QgZHJhd1JhbmdlID0gZ2V0RnVsbFByaW1pdGl2ZVJhbmdlKCBnZW8sIHJhbmdlLCBzdHJpZGUgKTtcblx0Y29uc3QgcHJpbWl0aXZlUmFuZ2VzID0gZ2V0UHJpbWl0aXZlR3JvdXBSYW5nZXMoIGdlbywgc3RyaWRlICk7XG5cdGlmICggISBwcmltaXRpdmVSYW5nZXMubGVuZ3RoICkge1xuXG5cdFx0cmV0dXJuIFsgZHJhd1JhbmdlIF07XG5cblx0fVxuXG5cdGNvbnN0IHJhbmdlcyA9IFtdO1xuXHRjb25zdCBkcmF3UmFuZ2VTdGFydCA9IGRyYXdSYW5nZS5vZmZzZXQ7XG5cdGNvbnN0IGRyYXdSYW5nZUVuZCA9IGRyYXdSYW5nZS5vZmZzZXQgKyBkcmF3UmFuZ2UuY291bnQ7XG5cblx0Ly8gQ3JlYXRlIGV2ZW50cyBmb3IgZ3JvdXAgYm91bmRhcmllc1xuXHRjb25zdCBwcmltaXRpdmVDb3VudCA9IGdldFZlcnRleENvdW50KCBnZW8gKSAvIHN0cmlkZTtcblx0Y29uc3QgZXZlbnRzID0gW107XG5cdGZvciAoIGNvbnN0IGdyb3VwIG9mIHByaW1pdGl2ZVJhbmdlcyApIHtcblxuXHRcdC8vIEFjY291bnQgZm9yIGNhc2VzIHdoZXJlIGdyb3VwIHNpemUgaXMgc2V0IHRvIEluZmluaXR5XG5cdFx0Y29uc3QgeyBvZmZzZXQsIGNvdW50IH0gPSBncm91cDtcblx0XHRjb25zdCBncm91cFN0YXJ0ID0gb2Zmc2V0O1xuXHRcdGNvbnN0IGdyb3VwQ291bnQgPSBpc0Zpbml0ZSggY291bnQgKSA/IGNvdW50IDogKCBwcmltaXRpdmVDb3VudCAtIG9mZnNldCApO1xuXHRcdGNvbnN0IGdyb3VwRW5kID0gKCBvZmZzZXQgKyBncm91cENvdW50ICk7XG5cblx0XHQvLyBPbmx5IGFkZCBldmVudHMgaWYgdGhlIGdyb3VwIGludGVyc2VjdHMgd2l0aCB0aGUgZHJhdyByYW5nZVxuXHRcdGlmICggZ3JvdXBTdGFydCA8IGRyYXdSYW5nZUVuZCAmJiBncm91cEVuZCA+IGRyYXdSYW5nZVN0YXJ0ICkge1xuXG5cdFx0XHRldmVudHMucHVzaCggeyBwb3M6IE1hdGgubWF4KCBkcmF3UmFuZ2VTdGFydCwgZ3JvdXBTdGFydCApLCBpc1N0YXJ0OiB0cnVlIH0gKTtcblx0XHRcdGV2ZW50cy5wdXNoKCB7IHBvczogTWF0aC5taW4oIGRyYXdSYW5nZUVuZCwgZ3JvdXBFbmQgKSwgaXNTdGFydDogZmFsc2UgfSApO1xuXG5cdFx0fVxuXG5cdH1cblxuXHQvLyBTb3J0IGV2ZW50cyBieSBwb3NpdGlvbiwgd2l0aCAnZW5kJyBldmVudHMgYmVmb3JlICdzdGFydCcgZXZlbnRzIGF0IHRoZSBzYW1lIHBvc2l0aW9uXG5cdGV2ZW50cy5zb3J0KCAoIGEsIGIgKSA9PiB7XG5cblx0XHRpZiAoIGEucG9zICE9PSBiLnBvcyApIHtcblxuXHRcdFx0cmV0dXJuIGEucG9zIC0gYi5wb3M7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gYS50eXBlID09PSAnZW5kJyA/IC0gMSA6IDE7XG5cblx0XHR9XG5cblx0fSApO1xuXG5cdC8vIHN3ZWVwIHRocm91Z2ggZXZlbnRzIGFuZCBjcmVhdGUgcmFuZ2VzIHdoZXJlIGFjdGl2ZUdyb3VwcyA+IDBcblx0bGV0IGFjdGl2ZUdyb3VwcyA9IDA7XG5cdGxldCBsYXN0UG9zID0gbnVsbDtcblx0Zm9yICggY29uc3QgZXZlbnQgb2YgZXZlbnRzICkge1xuXG5cdFx0Y29uc3QgbmV3UG9zID0gZXZlbnQucG9zO1xuXHRcdGlmICggYWN0aXZlR3JvdXBzICE9PSAwICYmIG5ld1BvcyAhPT0gbGFzdFBvcyApIHtcblxuXHRcdFx0cmFuZ2VzLnB1c2goIHtcblx0XHRcdFx0b2Zmc2V0OiBsYXN0UG9zLFxuXHRcdFx0XHRjb3VudDogbmV3UG9zIC0gbGFzdFBvcyxcblx0XHRcdH0gKTtcblxuXHRcdH1cblxuXHRcdGFjdGl2ZUdyb3VwcyArPSBldmVudC5pc1N0YXJ0ID8gMSA6IC0gMTtcblx0XHRsYXN0UG9zID0gbmV3UG9zO1xuXG5cdH1cblxuXHRyZXR1cm4gcmFuZ2VzO1xuXG59XG4iLCAiLyoqIEBpbXBvcnQgeyBCdWZmZXJHZW9tZXRyeSwgU3BoZXJlLCBCb3gzLCBJbnRlcnNlY3Rpb24sIE1hdGVyaWFsLCBPYmplY3QzRCwgUmF5Y2FzdGVyIH0gZnJvbSAndGhyZWUnICovXG4vKiogQGltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnICovXG4vKiogQGltcG9ydCB7IEludGVyc2VjdHNCb3VuZHNDYWxsYmFjaywgSW50ZXJzZWN0c1JhbmdlQ2FsbGJhY2ssIEJvdW5kc1RyYXZlcnNlT3JkZXJDYWxsYmFjaywgSW50ZXJzZWN0c1Jhbmdlc0NhbGxiYWNrIH0gZnJvbSAnLi9CVkguanMnICovXG5pbXBvcnQgeyBCdWZmZXJBdHRyaWJ1dGUsIEZyb250U2lkZSwgUmF5LCBWZWN0b3IzLCBNYXRyaXg0IH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgU0tJUF9HRU5FUkFUSU9OLCBCWVRFU19QRVJfTk9ERSwgVUlOVDMyX1BFUl9OT0RFLCBGTE9BVDMyX0VQU0lMT04gfSBmcm9tICcuL0NvbnN0YW50cy5qcyc7XG5pbXBvcnQgeyBPcmllbnRlZEJveCB9IGZyb20gJy4uL21hdGgvT3JpZW50ZWRCb3guanMnO1xuaW1wb3J0IHsgRXh0ZW5kZWRUcmlhbmdsZVBvb2wgfSBmcm9tICcuLi91dGlscy9FeHRlbmRlZFRyaWFuZ2xlUG9vbC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb1BvaW50IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvUG9pbnQuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiB9IGZyb20gJy4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuaW1wb3J0IHsgaXRlcmF0ZU92ZXJUcmlhbmdsZXMgfSBmcm9tICcuL3V0aWxzL2l0ZXJhdGlvblV0aWxzLmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByZWZpdCB9IGZyb20gJy4vY2FzdC9yZWZpdC5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgcmF5Y2FzdCB9IGZyb20gJy4vY2FzdC9yYXljYXN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByYXljYXN0Rmlyc3QgfSBmcm9tICcuL2Nhc3QvcmF5Y2FzdEZpcnN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnkgfSBmcm9tICcuL2Nhc3QvaW50ZXJzZWN0c0dlb21ldHJ5LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvR2VvbWV0cnkuZ2VuZXJhdGVkLmpzJztcblxuaW1wb3J0IHsgaXRlcmF0ZU92ZXJUcmlhbmdsZXNfaW5kaXJlY3QgfSBmcm9tICcuL3V0aWxzL2l0ZXJhdGlvblV0aWxzX2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByZWZpdF9pbmRpcmVjdCB9IGZyb20gJy4vY2FzdC9yZWZpdF9pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgcmF5Y2FzdF9pbmRpcmVjdCB9IGZyb20gJy4vY2FzdC9yYXljYXN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyByYXljYXN0Rmlyc3RfaW5kaXJlY3QgfSBmcm9tICcuL2Nhc3QvcmF5Y2FzdEZpcnN0X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgfSBmcm9tICcuL2Nhc3QvaW50ZXJzZWN0c0dlb21ldHJ5X2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5X2luZGlyZWN0IH0gZnJvbSAnLi9jYXN0L2Nsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QuZ2VuZXJhdGVkLmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgY29udmVydFJheWNhc3RJbnRlcnNlY3QgfSBmcm9tICcuLi91dGlscy9HZW9tZXRyeVJheUludGVyc2VjdFV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBHZW9tZXRyeUJWSCB9IGZyb20gJy4vR2VvbWV0cnlCVkguanMnO1xuXG5jb25zdCBfb2JiID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3QgX3JheSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUmF5KCk7XG5jb25zdCBfZGlyZWN0aW9uID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfaW52ZXJzZU1hdHJpeCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuY29uc3QgX3dvcmxkU2NhbGUgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IF9nZXR0ZXJzID0gWyAnZ2V0WCcsICdnZXRZJywgJ2dldFonIF07XG5cbi8qKlxuICogQGNhbGxiYWNrIEludGVyc2VjdHNUcmlhbmdsZUNhbGxiYWNrXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlIC0gVGhlIHRyaWFuZ2xlIHByaW1pdGl2ZSBpbiBsb2NhbCBzcGFjZS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4IC0gVGhlIGluZGV4IG9mIHRoZSB0cmlhbmdsZSBpbiB0aGUgZ2VvbWV0cnkuXG4gKiBAcGFyYW0ge2Jvb2xlYW59IGNvbnRhaW5lZCAtIFdoZXRoZXIgdGhlIG5vZGUgYm91bmRzIGFyZSBmdWxseSBjb250YWluZWQgYnkgdGhlIHF1ZXJ5IHNoYXBlLlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoIC0gVGhlIGRlcHRoIG9mIHRoZSBub2RlIGluIHRoZSB0cmVlLlxuICogQHJldHVybnMge2Jvb2xlYW59IFJldHVybiBgdHJ1ZWAgdG8gc3RvcCB0cmF2ZXJzYWwuXG4gKi9cblxuLyoqXG4gKiBAY2FsbGJhY2sgSW50ZXJzZWN0c1RyaWFuZ2xlc0NhbGxiYWNrXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlMSAtIFRyaWFuZ2xlIGZyb20gdGhpcyBCVkggaW4gbG9jYWwgc3BhY2UuXG4gKiBAcGFyYW0ge0V4dGVuZGVkVHJpYW5nbGV9IHRyaWFuZ2xlMiAtIFRyaWFuZ2xlIGZyb20gYG90aGVyQnZoYCwgdHJhbnNmb3JtZWQgaW50byBsb2NhbCBzcGFjZS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4MSAtIFRyaWFuZ2xlIGluZGV4IGluIHRoZSBmaXJzdCBnZW9tZXRyeS5cbiAqIEBwYXJhbSB7bnVtYmVyfSB0cmlhbmdsZUluZGV4MiAtIFRyaWFuZ2xlIGluZGV4IGluIHRoZSBzZWNvbmQgZ2VvbWV0cnkuXG4gKiBAcGFyYW0ge251bWJlcn0gZGVwdGgxIC0gRGVwdGggb2YgdGhlIG5vZGUgaW4gdGhlIGZpcnN0IEJWSC5cbiAqIEBwYXJhbSB7bnVtYmVyfSBub2RlSW5kZXgxIC0gTm9kZSBpbmRleCBpbiB0aGUgZmlyc3QgQlZILlxuICogQHBhcmFtIHtudW1iZXJ9IGRlcHRoMiAtIERlcHRoIG9mIHRoZSBub2RlIGluIHRoZSBzZWNvbmQgQlZILlxuICogQHBhcmFtIHtudW1iZXJ9IG5vZGVJbmRleDIgLSBOb2RlIGluZGV4IGluIHRoZSBzZWNvbmQgQlZILlxuICogQHJldHVybnMge2Jvb2xlYW59IFJldHVybiBgdHJ1ZWAgdG8gc3RvcCB0cmF2ZXJzYWwuXG4gKi9cblxuLyoqXG4gKiBQbGFpbi1vYmplY3QgcmVwcmVzZW50YXRpb24gb2YgYSBgTWVzaEJWSGAgcHJvZHVjZWQgYnkgYE1lc2hCVkguc2VyaWFsaXplYCBhbmRcbiAqIGNvbnN1bWVkIGJ5IGBNZXNoQlZILmRlc2VyaWFsaXplYC4gU3VpdGFibGUgZm9yIHRyYW5zZmVyIGFjcm9zcyBXZWJXb3JrZXIgYm91bmRhcmllc1xuICogb3Igc3RvcmFnZSwgd2l0aCBvcHRpb25hbCBidWZmZXIgc2hhcmluZyB2aWEgYFNoYXJlZEFycmF5QnVmZmVyYC5cbiAqXG4gKiBAdHlwZWRlZiB7T2JqZWN0fSBTZXJpYWxpemVkQlZIXG4gKiBAcHJvcGVydHkge0FycmF5PEFycmF5QnVmZmVyPn0gcm9vdHMgLSBCVkggcm9vdCBub2RlIGJ1ZmZlcnMuXG4gKiBAcHJvcGVydHkge0ludDMyQXJyYXl8VWludDMyQXJyYXl8VWludDE2QXJyYXl8bnVsbH0gaW5kZXggLSBTZXJpYWxpemVkIGdlb21ldHJ5IGluZGV4IGJ1ZmZlci5cbiAqIEBwcm9wZXJ0eSB7VWludDMyQXJyYXl8VWludDE2QXJyYXl8bnVsbH0gaW5kaXJlY3RCdWZmZXIgLSBJbmRpcmVjdCBwcmltaXRpdmUgaW5kZXggYnVmZmVyLCBvciBgbnVsbGBcbiAqICAgaWYgdGhlIEJWSCB3YXMgbm90IGJ1aWx0IGluIGluZGlyZWN0IG1vZGUuXG4gKi9cblxuLyoqXG4gKiBAdHlwZWRlZiB7T2JqZWN0fSBIaXRQb2ludEluZm9cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yM30gcG9pbnQgLSBUaGUgY2xvc2VzdCBwb2ludCBvbiB0aGUgbWVzaCBzdXJmYWNlLlxuICogQHByb3BlcnR5IHtudW1iZXJ9IGRpc3RhbmNlIC0gRGlzdGFuY2UgZnJvbSB0aGUgcXVlcnkgcG9pbnQgdG8gdGhlIGNsb3Nlc3QgcG9pbnQuXG4gKiBAcHJvcGVydHkge251bWJlcn0gZmFjZUluZGV4IC0gSW5kZXggb2YgdGhlIHRyaWFuZ2xlIGNvbnRhaW5pbmcgdGhlIGNsb3Nlc3QgcG9pbnQuIENhbiBiZVxuICogICBwYXNzZWQgdG8gYGdldFRyaWFuZ2xlSGl0UG9pbnRJbmZvYCB0byByZXRyaWV2ZSBVViwgbm9ybWFsLCBhbmQgbWF0ZXJpYWwgaW5kZXguXG4gKi9cblxuLyoqXG4gKiBUaGUgTWVzaEJWSCBnZW5lcmF0aW9uIHByb2Nlc3MgbW9kaWZpZXMgdGhlIGdlb21ldHJ5J3MgaW5kZXggYnVmZmVyQXR0cmlidXRlIGluIHBsYWNlIHRvIHNhdmVcbiAqIG1lbW9yeS4gVGhlIEJWSCBjb25zdHJ1Y3Rpb24gd2lsbCB1c2UgdGhlIGdlb21ldHJ5J3MgYm91bmRpbmdCb3ggaWYgaXQgZXhpc3RzIG9yIHNldCBpdCBpZiBpdFxuICogZG9lcyBub3QuIFRoZSBCVkggd2lsbCBubyBsb25nZXIgd29yayBjb3JyZWN0bHkgaWYgdGhlIGluZGV4IGJ1ZmZlciBpcyBtb2RpZmllZC5cbiAqXG4gKiBPbmx5IHRyaWFuZ2xlcyB3aXRoaW4gdGhlIGdlb21ldHJ5J3MgZHJhdyByYW5nZSAob3IgcHJvdmlkZWQgYHJhbmdlYCBvcHRpb24pIGFyZSBpbmNsdWRlZCBpbiB0aGVcbiAqIEJWSC4gV2hlbiBhIGdlb21ldHJ5IGhhcyBtdWx0aXBsZSBncm91cHMsIG9ubHkgdHJpYW5nbGVzIHdpdGhpbiB0aGUgZGVmaW5lZCBncm91cCByYW5nZXMgYXJlXG4gKiBpbmNsdWRlZC4gVHJpYW5nbGVzIGluIGdhcHMgYmV0d2VlbiBncm91cHMgYXJlIGV4Y2x1ZGVkLlxuICpcbiAqIE5vdGUgdGhhdCBhbGwgcXVlcnkgZnVuY3Rpb25zIGV4cGVjdCBhcmd1bWVudHMgaW4gbG9jYWwgc3BhY2Ugb2YgdGhlIEJWSCBhbmQgcmV0dXJuIHJlc3VsdHMgaW5cbiAqIGxvY2FsIHNwYWNlLCBhcyB3ZWxsLiBJZiB3b3JsZCBzcGFjZSByZXN1bHRzIGFyZSBuZWVkZWQgdGhleSBtdXN0IGJlIHRyYW5zZm9ybWVkIGludG8gd29ybGQgc3BhY2VcbiAqIHVzaW5nIGBvYmplY3QubWF0cml4V29ybGRgLlxuICpcbiAqIEBwYXJhbSB7QnVmZmVyR2VvbWV0cnl9IGdlb21ldHJ5XG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdIC0gU2FtZSBvcHRpb25zIGFzIHtAbGluayBHZW9tZXRyeUJWSH0uXG4gKiBAZXh0ZW5kcyBHZW9tZXRyeUJWSFxuICovXG5leHBvcnQgY2xhc3MgTWVzaEJWSCBleHRlbmRzIEdlb21ldHJ5QlZIIHtcblxuXHQvKipcblx0ICogR2VuZXJhdGVzIGEgcmVwcmVzZW50YXRpb24gb2YgdGhlIGNvbXBsZXRlIGJvdW5kcyB0cmVlIGFuZCB0aGUgZ2VvbWV0cnkgaW5kZXggYnVmZmVyIHdoaWNoXG5cdCAqIGNhbiBiZSB1c2VkIHRvIHJlY3JlYXRlIGEgYm91bmRzIHRyZWUgdXNpbmcgdGhlIGBkZXNlcmlhbGl6ZWAgZnVuY3Rpb24uIFRoZSBgc2VyaWFsaXplYCBhbmRcblx0ICogYGRlc2VyaWFsaXplYCBmdW5jdGlvbnMgY2FuIGJlIHVzZWQgdG8gZ2VuZXJhdGUgYSBNZXNoQlZIIGFzeW5jaHJvbm91c2x5IGluIGEgYmFja2dyb3VuZCB3ZWJcblx0ICogd29ya2VyIHRvIHByZXZlbnQgdGhlIG1haW4gdGhyZWFkIGZyb20gc3R1dHRlcmluZy4gVGhlIEJWSCByb290cyBidWZmZXIgc3RvcmVkIGluIHRoZVxuXHQgKiBzZXJpYWxpemVkIHJlcHJlc2VudGF0aW9uIGFyZSB0aGUgc2FtZSBhcyB0aGUgb25lcyB1c2VkIGJ5IHRoZSBvcmlnaW5hbCBCVkggc28gdGhleSBzaG91bGRcblx0ICogbm90IGJlIG1vZGlmaWVkLiBJZiBgU2hhcmVkQXJyYXlCdWZmZXJzYCBhcmUgdXNlZCB0aGVuIHRoZSBzYW1lIEJWSCBtZW1vcnkgY2FuIGJlIHVzZWQgZm9yXG5cdCAqIG11bHRpcGxlIEJWSCBpbiBtdWx0aXBsZSBXZWJXb3JrZXJzLlxuXHQgKlxuXHQgKiBAc3RhdGljXG5cdCAqIEBwYXJhbSB7TWVzaEJWSH0gYnZoIC0gVGhlIEJWSCB0byBzZXJpYWxpemUuXG5cdCAqIEBwYXJhbSB7T2JqZWN0fSBbb3B0aW9uc11cblx0ICogQHBhcmFtIHtib29sZWFufSBbb3B0aW9ucy5jbG9uZUJ1ZmZlcnM9dHJ1ZV0gLSBJZiBgdHJ1ZWAsIHRoZSBpbmRleCBhbmQgQlZIIHJvb3QgYnVmZmVyc1xuXHQgKiAgIGFyZSBjbG9uZWQgc28gdGhlIHNlcmlhbGl6ZWQgZGF0YSBpcyBpbmRlcGVuZGVudCBvZiB0aGUgbGl2ZSBCVkguXG5cdCAqIEByZXR1cm5zIHtTZXJpYWxpemVkQlZIfVxuXHQgKi9cblx0c3RhdGljIHNlcmlhbGl6ZSggYnZoLCBvcHRpb25zID0ge30gKSB7XG5cblx0XHRvcHRpb25zID0ge1xuXHRcdFx0Y2xvbmVCdWZmZXJzOiB0cnVlLFxuXHRcdFx0Li4ub3B0aW9ucyxcblx0XHR9O1xuXG5cdFx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdFx0Y29uc3Qgcm9vdERhdGEgPSBidmguX3Jvb3RzO1xuXHRcdGNvbnN0IGluZGlyZWN0QnVmZmVyID0gYnZoLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBpbmRleEF0dHJpYnV0ZSA9IGdlb21ldHJ5LmdldEluZGV4KCk7XG5cdFx0Y29uc3QgcmVzdWx0ID0ge1xuXHRcdFx0dmVyc2lvbjogMSxcblx0XHRcdHJvb3RzOiBudWxsLFxuXHRcdFx0aW5kZXg6IG51bGwsXG5cdFx0XHRpbmRpcmVjdEJ1ZmZlcjogbnVsbCxcblx0XHR9O1xuXHRcdGlmICggb3B0aW9ucy5jbG9uZUJ1ZmZlcnMgKSB7XG5cblx0XHRcdHJlc3VsdC5yb290cyA9IHJvb3REYXRhLm1hcCggcm9vdCA9PiByb290LnNsaWNlKCkgKTtcblx0XHRcdHJlc3VsdC5pbmRleCA9IGluZGV4QXR0cmlidXRlID8gaW5kZXhBdHRyaWJ1dGUuYXJyYXkuc2xpY2UoKSA6IG51bGw7XG5cdFx0XHRyZXN1bHQuaW5kaXJlY3RCdWZmZXIgPSBpbmRpcmVjdEJ1ZmZlciA/IGluZGlyZWN0QnVmZmVyLnNsaWNlKCkgOiBudWxsO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmVzdWx0LnJvb3RzID0gcm9vdERhdGE7XG5cdFx0XHRyZXN1bHQuaW5kZXggPSBpbmRleEF0dHJpYnV0ZSA/IGluZGV4QXR0cmlidXRlLmFycmF5IDogbnVsbDtcblx0XHRcdHJlc3VsdC5pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgYSBuZXcgTWVzaEJWSCBpbnN0YW5jZSBmcm9tIHRoZSBzZXJpYWxpemVkIGRhdGEuIGBnZW9tZXRyeWAgaXMgdGhlIGdlb21ldHJ5IHVzZWRcblx0ICogdG8gZ2VuZXJhdGUgdGhlIG9yaWdpbmFsIEJWSCBgZGF0YWAgd2FzIGRlcml2ZWQgZnJvbS4gVGhlIHJvb3QgYnVmZmVycyBzdG9yZWQgaW4gYGRhdGFgXG5cdCAqIGFyZSBzZXQgZGlyZWN0bHkgb24gdGhlIG5ldyBCVkggc28gdGhlIG1lbW9yeSBpcyBzaGFyZWQuXG5cdCAqXG5cdCAqIEBzdGF0aWNcblx0ICogQHBhcmFtIHtTZXJpYWxpemVkQlZIfSBkYXRhIC0gU2VyaWFsaXplZCBCVkggZGF0YS5cblx0ICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gZ2VvbWV0cnkgLSBUaGUgZ2VvbWV0cnkgdGhlIEJWSCB3YXMgb3JpZ2luYWxseSBidWlsdCBmcm9tLlxuXHQgKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG5cdCAqIEBwYXJhbSB7Ym9vbGVhbn0gW29wdGlvbnMuc2V0SW5kZXg9dHJ1ZV0gLSBJZiBgdHJ1ZWAsIHNldHMgYGdlb21ldHJ5LmluZGV4YCBmcm9tIHRoZVxuXHQgKiAgIHNlcmlhbGl6ZWQgaW5kZXggYnVmZmVyIChjcmVhdGluZyBvbmUgaWYgbm9uZSBleGlzdHMpLlxuXHQgKiBAcmV0dXJucyB7TWVzaEJWSH1cblx0ICovXG5cdHN0YXRpYyBkZXNlcmlhbGl6ZSggZGF0YSwgZ2VvbWV0cnksIG9wdGlvbnMgPSB7fSApIHtcblxuXHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRzZXRJbmRleDogdHJ1ZSxcblx0XHRcdGluZGlyZWN0OiBCb29sZWFuKCBkYXRhLmluZGlyZWN0QnVmZmVyICksXG5cdFx0XHQuLi5vcHRpb25zLFxuXHRcdH07XG5cblx0XHRjb25zdCB7IGluZGV4LCByb290cywgaW5kaXJlY3RCdWZmZXIgfSA9IGRhdGE7XG5cblx0XHQvLyBoYW5kbGUgYmFja3dhcmRzIGNvbXBhdGliaWxpdHkgYnkgZml4aW5nIHVwIHRoZSBidWZmZXIgcm9vdHNcblx0XHQvLyBzZWUgaXNzdWUgZ2tqb2huc29uL3RocmVlLW1lc2gtYnZoIzc1OVxuXHRcdGlmICggISBkYXRhLnZlcnNpb24gKSB7XG5cblx0XHRcdGNvbnNvbGUud2Fybihcblx0XHRcdFx0J01lc2hCVkguZGVzZXJpYWxpemU6IFNlcmlhbGl6YXRpb24gZm9ybWF0IGhhcyBiZWVuIGNoYW5nZWQgYW5kIHdpbGwgYmUgZml4ZWQgdXAuICcgK1xuXHRcdFx0XHQnSXQgaXMgcmVjb21tZW5kZWQgdG8gcmVnZW5lcmF0ZSBhbnkgc3RvcmVkIHNlcmlhbGl6ZWQgZGF0YS4nXG5cdFx0XHQpO1xuXHRcdFx0Zml4dXBWZXJzaW9uMCggcm9vdHMgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGJ2aCA9IG5ldyBNZXNoQlZIKCBnZW9tZXRyeSwgeyAuLi5vcHRpb25zLCBbIFNLSVBfR0VORVJBVElPTiBdOiB0cnVlIH0gKTtcblx0XHRidmguX3Jvb3RzID0gcm9vdHM7XG5cdFx0YnZoLl9pbmRpcmVjdEJ1ZmZlciA9IGluZGlyZWN0QnVmZmVyIHx8IG51bGw7XG5cblx0XHRpZiAoIG9wdGlvbnMuc2V0SW5kZXggKSB7XG5cblx0XHRcdGNvbnN0IGluZGV4QXR0cmlidXRlID0gZ2VvbWV0cnkuZ2V0SW5kZXgoKTtcblx0XHRcdGlmICggaW5kZXhBdHRyaWJ1dGUgPT09IG51bGwgKSB7XG5cblx0XHRcdFx0Y29uc3QgbmV3SW5kZXggPSBuZXcgQnVmZmVyQXR0cmlidXRlKCBkYXRhLmluZGV4LCAxLCBmYWxzZSApO1xuXHRcdFx0XHRnZW9tZXRyeS5zZXRJbmRleCggbmV3SW5kZXggKTtcblxuXHRcdFx0fSBlbHNlIGlmICggaW5kZXhBdHRyaWJ1dGUuYXJyYXkgIT09IGluZGV4ICkge1xuXG5cdFx0XHRcdGluZGV4QXR0cmlidXRlLmFycmF5LnNldCggaW5kZXggKTtcblx0XHRcdFx0aW5kZXhBdHRyaWJ1dGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gYnZoO1xuXG5cdFx0Ly8gY29udmVydCB2ZXJzaW9uIDAgc2VyaWFsaXplZCBkYXRhICh1aW50MzIgaW5kaWNlcykgdG8gdmVyc2lvbiAxIChub2RlIGluZGljZXMpXG5cdFx0ZnVuY3Rpb24gZml4dXBWZXJzaW9uMCggcm9vdHMgKSB7XG5cblx0XHRcdGZvciAoIGxldCByb290SW5kZXggPSAwOyByb290SW5kZXggPCByb290cy5sZW5ndGg7IHJvb3RJbmRleCArKyApIHtcblxuXHRcdFx0XHRjb25zdCByb290ID0gcm9vdHNbIHJvb3RJbmRleCBdO1xuXHRcdFx0XHRjb25zdCB1aW50MzJBcnJheSA9IG5ldyBVaW50MzJBcnJheSggcm9vdCApO1xuXHRcdFx0XHRjb25zdCB1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggcm9vdCApO1xuXG5cdFx0XHRcdC8vIGl0ZXJhdGUgb3ZlciBub2RlcyBhbmQgY29udmVydCByaWdodCBjaGlsZCBvZmZzZXRzXG5cdFx0XHRcdGZvciAoIGxldCBub2RlID0gMCwgbCA9IHJvb3QuYnl0ZUxlbmd0aCAvIEJZVEVTX1BFUl9OT0RFOyBub2RlIDwgbDsgbm9kZSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IG5vZGUzMkluZGV4ID0gVUlOVDMyX1BFUl9OT0RFICogbm9kZTtcblx0XHRcdFx0XHRjb25zdCBub2RlMTZJbmRleCA9IDIgKiBub2RlMzJJbmRleDtcblx0XHRcdFx0XHRpZiAoICEgSVNfTEVBRiggbm9kZTE2SW5kZXgsIHVpbnQxNkFycmF5ICkgKSB7XG5cblx0XHRcdFx0XHRcdC8vIGNvbnZlcnQgYWJzb2x1dGUgcmlnaHQgY2hpbGQgb2Zmc2V0IHRvIHJlbGF0aXZlIG9mZnNldFxuXHRcdFx0XHRcdFx0dWludDMyQXJyYXlbIG5vZGUzMkluZGV4ICsgNiBdID0gdWludDMyQXJyYXlbIG5vZGUzMkluZGV4ICsgNiBdIC8gVUlOVDMyX1BFUl9OT0RFIC0gbm9kZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0Z2V0IHByaW1pdGl2ZVN0cmlkZSgpIHtcblxuXHRcdHJldHVybiAzO1xuXG5cdH1cblxuXHQvKipcblx0ICogSGVscGVyIGZ1bmN0aW9uIGZvciB1c2Ugd2hlbiBgaW5kaXJlY3RgIGlzIHNldCB0byB0cnVlLiBUaGlzIGZ1bmN0aW9uIHRha2VzIGEgdHJpYW5nbGVcblx0ICogaW5kZXggaW4gdGhlIEJWSCBsYXlvdXQgYW5kIHJldHVybnMgdGhlIGFzc29jaWF0ZWQgdHJpYW5nbGUgaW5kZXggaW4gdGhlIGdlb21ldHJ5IGluZGV4XG5cdCAqIGJ1ZmZlciBvciBwb3NpdGlvbiBhdHRyaWJ1dGUuXG5cdCAqIEB0eXBlIHtmdW5jdGlvbihudW1iZXIpOiBudW1iZXJ9XG5cdCAqIEByZWFkb25seVxuXHQgKi9cblx0Z2V0IHJlc29sdmVUcmlhbmdsZUluZGV4KCkge1xuXG5cdFx0cmV0dXJuIHRoaXMucmVzb2x2ZVByaW1pdGl2ZUluZGV4O1xuXG5cdH1cblxuXHRjb25zdHJ1Y3RvciggZ2VvbWV0cnksIG9wdGlvbnMgPSB7fSApIHtcblxuXHRcdGlmICggb3B0aW9ucy5tYXhMZWFmVHJpcyApIHtcblxuXHRcdFx0Y29uc29sZS53YXJuKCAnTWVzaEJWSDogXCJtYXhMZWFmVHJpc1wiIG9wdGlvbiBoYXMgYmVlbiBkZXByZWNhdGVkLiBVc2UgXCJ0YXJnZXRMZWFmU2l6ZVwiLCBpbnN0ZWFkLicgKTtcblx0XHRcdG9wdGlvbnMgPSB7XG5cdFx0XHRcdC4uLm9wdGlvbnMsXG5cdFx0XHRcdHRhcmdldExlYWZTaXplOiBvcHRpb25zLm1heExlYWZUcmlzLFxuXHRcdFx0fTtcblxuXHRcdH1cblxuXHRcdHN1cGVyKCBnZW9tZXRyeSwgb3B0aW9ucyApO1xuXG5cdH1cblxuXHQvKipcblx0ICogQWRqdXN0cyBhbGwgdHJpYW5nbGUgb2Zmc2V0cyBzdG9yZWQgaW4gdGhlIEJWSCBieSB0aGUgZ2l2ZW4gb2Zmc2V0LiBUaGlzIGlzIHVzZWZ1bCB3aGVuIHRoZVxuXHQgKiB0cmlhbmdsZSBkYXRhIGhhcyBiZWVuIGNvbXBhY3RlZCBvciBzaGlmdGVkIGluIHRoZSBnZW9tZXRyeSBidWZmZXJzIChlLmcuIGluIGBCYXRjaGVkTWVzaGBcblx0ICogd2hlbiBnZW9tZXRyaWVzIGFyZSBjb21wYWN0ZWQgdXNpbmcgdGhlICdvcHRpbWl6ZScgZnVuY3Rpb24gb3IgY29uc3RydWN0aW5nIGEgJ21lcmdlZCcgQlZIKS5cblx0ICogVGhpcyBmdW5jdGlvbiBvbmx5IGFkanVzdHMgdGhlIEJWSCB0byBwb2ludCB0byBkaWZmZXJlbnQgdHJpYW5nbGVzIGluIHRoZSBnZW9tZXRyeS4gVGhlXG5cdCAqIGdlb21ldHJ5J3MgaW5kZXggYnVmZmVyIGFuZC9vciBwb3NpdGlvbiBhdHRyaWJ1dGVzIG11c3QgYmUgdXBkYXRlZCBzZXBhcmF0ZWx5IHRvIG1hdGNoLlxuXHQgKlxuXHQgKiBAcGFyYW0ge251bWJlcn0gb2Zmc2V0XG5cdCAqIEByZXR1cm5zIHt2b2lkfVxuXHQgKi9cblx0Ly8gaW1wbGVtZW50IGFic3RyYWN0IG1ldGhvZHMgZnJvbSBCVkggYmFzZSBjbGFzc1xuXHRzaGlmdFRyaWFuZ2xlT2Zmc2V0cyggb2Zmc2V0ICkge1xuXG5cdFx0cmV0dXJuIHN1cGVyLnNoaWZ0UHJpbWl0aXZlT2Zmc2V0cyggb2Zmc2V0ICk7XG5cblx0fVxuXG5cdC8vIHdyaXRlIHByaW1pdGl2ZSBib3VuZHMgdG8gdGhlIGJ1ZmZlciAtIHVzZWQgb25seSBmb3IgdmFsaWRhdGVCb3VuZHMgYXQgdGhlIG1vbWVudFxuXHR3cml0ZVByaW1pdGl2ZUJvdW5kcyggaSwgdGFyZ2V0QnVmZmVyLCBiYXNlSW5kZXggKSB7XG5cblx0XHRjb25zdCBnZW9tZXRyeSA9IHRoaXMuZ2VvbWV0cnk7XG5cdFx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB0aGlzLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXG5cdFx0Y29uc3QgdHJpID0gaW5kaXJlY3RCdWZmZXIgPyBpbmRpcmVjdEJ1ZmZlclsgaSBdIDogaTtcblx0XHRjb25zdCB0cmkzID0gdHJpICogMztcblxuXHRcdGxldCBhaSA9IHRyaTMgKyAwO1xuXHRcdGxldCBiaSA9IHRyaTMgKyAxO1xuXHRcdGxldCBjaSA9IHRyaTMgKyAyO1xuXG5cdFx0aWYgKCBpbmRleCApIHtcblxuXHRcdFx0YWkgPSBpbmRleFsgYWkgXTtcblx0XHRcdGJpID0gaW5kZXhbIGJpIF07XG5cdFx0XHRjaSA9IGluZGV4WyBjaSBdO1xuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGVsID0gMDsgZWwgPCAzOyBlbCArKyApIHtcblxuXHRcdFx0Y29uc3QgYSA9IHBvc0F0dHJbIF9nZXR0ZXJzWyBlbCBdIF0oIGFpICk7XG5cdFx0XHRjb25zdCBiID0gcG9zQXR0clsgX2dldHRlcnNbIGVsIF0gXSggYmkgKTtcblx0XHRcdGNvbnN0IGMgPSBwb3NBdHRyWyBfZ2V0dGVyc1sgZWwgXSBdKCBjaSApO1xuXG5cdFx0XHRsZXQgbWluID0gYTtcblx0XHRcdGlmICggYiA8IG1pbiApIG1pbiA9IGI7XG5cdFx0XHRpZiAoIGMgPCBtaW4gKSBtaW4gPSBjO1xuXG5cdFx0XHRsZXQgbWF4ID0gYTtcblx0XHRcdGlmICggYiA+IG1heCApIG1heCA9IGI7XG5cdFx0XHRpZiAoIGMgPiBtYXggKSBtYXggPSBjO1xuXG5cdFx0XHQvLyBXcml0ZSBpbiBtaW4vbWF4IGZvcm1hdCBbbWlueCwgbWlueSwgbWlueiwgbWF4eCwgbWF4eSwgbWF4el1cblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgZWwgXSA9IG1pbjtcblx0XHRcdHRhcmdldEJ1ZmZlclsgYmFzZUluZGV4ICsgZWwgKyAzIF0gPSBtYXg7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gdGFyZ2V0QnVmZmVyO1xuXG5cdH1cblxuXHQvLyBwcmVjb21wdXRlcyB0aGUgYm91bmRpbmcgYm94IGZvciBlYWNoIHRyaWFuZ2xlOyByZXF1aXJlZCBmb3IgcXVpY2tseSBjYWxjdWxhdGluZyB0cmVlIHNwbGl0cy5cblx0Ly8gcmVzdWx0IGlzIGFuIGFycmF5IG9mIHNpemUgY291bnQgKiA2IHdoZXJlIHRyaWFuZ2xlIGkgbWFwcyB0byBhXG5cdC8vIFt4X2NlbnRlciwgeF9kZWx0YSwgeV9jZW50ZXIsIHlfZGVsdGEsIHpfY2VudGVyLCB6X2RlbHRhXSB0dXBsZSBzdGFydGluZyBhdCBpbmRleCAoaSAtIG9mZnNldCkgKiA2LFxuXHQvLyByZXByZXNlbnRpbmcgdGhlIGNlbnRlciBhbmQgaGFsZi1leHRlbnQgaW4gZWFjaCBkaW1lbnNpb24gb2YgdHJpYW5nbGUgaVxuXHRjb21wdXRlUHJpbWl0aXZlQm91bmRzKCBvZmZzZXQsIGNvdW50LCB0YXJnZXRCdWZmZXIgKSB7XG5cblx0XHRjb25zdCBnZW9tZXRyeSA9IHRoaXMuZ2VvbWV0cnk7XG5cdFx0Y29uc3QgaW5kaXJlY3RCdWZmZXIgPSB0aGlzLl9pbmRpcmVjdEJ1ZmZlcjtcblx0XHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXHRcdGNvbnN0IG5vcm1hbGl6ZWQgPSBwb3NBdHRyLm5vcm1hbGl6ZWQ7XG5cblx0XHRpZiAoIG9mZnNldCA8IDAgfHwgY291bnQgKyBvZmZzZXQgLSB0YXJnZXRCdWZmZXIub2Zmc2V0ID4gdGFyZ2V0QnVmZmVyLmxlbmd0aCAvIDYgKSB7XG5cblx0XHRcdHRocm93IG5ldyBFcnJvciggJ01lc2hCVkg6IGNvbXB1dGUgdHJpYW5nbGUgYm91bmRzIHJhbmdlIGlzIGludmFsaWQuJyApO1xuXG5cdFx0fVxuXG5cdFx0Ly8gdXNlZCBmb3Igbm9uLW5vcm1hbGl6ZWQgcG9zaXRpb25zXG5cdFx0Y29uc3QgcG9zQXJyID0gcG9zQXR0ci5hcnJheTtcblxuXHRcdC8vIHN1cHBvcnQgZm9yIGFuIGludGVybGVhdmVkIHBvc2l0aW9uIGJ1ZmZlclxuXHRcdGNvbnN0IGJ1ZmZlck9mZnNldCA9IHBvc0F0dHIub2Zmc2V0IHx8IDA7XG5cdFx0bGV0IHN0cmlkZSA9IDM7XG5cdFx0aWYgKCBwb3NBdHRyLmlzSW50ZXJsZWF2ZWRCdWZmZXJBdHRyaWJ1dGUgKSB7XG5cblx0XHRcdHN0cmlkZSA9IHBvc0F0dHIuZGF0YS5zdHJpZGU7XG5cblx0XHR9XG5cblx0XHQvLyB1c2VkIGZvciBub3JtYWxpemVkIHBvc2l0aW9uc1xuXHRcdGNvbnN0IGdldHRlcnMgPSBbICdnZXRYJywgJ2dldFknLCAnZ2V0WicgXTtcblx0XHRjb25zdCB3cml0ZU9mZnNldCA9IHRhcmdldEJ1ZmZlci5vZmZzZXQ7XG5cblx0XHQvLyBpdGVyYXRlIG92ZXIgdGhlIHRyaWFuZ2xlIHJhbmdlXG5cdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHRyaSA9IGluZGlyZWN0QnVmZmVyID8gaW5kaXJlY3RCdWZmZXJbIGkgXSA6IGk7XG5cdFx0XHRjb25zdCB0cmkzID0gdHJpICogMztcblx0XHRcdGNvbnN0IGJvdW5kc0luZGV4T2Zmc2V0ID0gKCBpIC0gd3JpdGVPZmZzZXQgKSAqIDY7XG5cblx0XHRcdGxldCBhaSA9IHRyaTMgKyAwO1xuXHRcdFx0bGV0IGJpID0gdHJpMyArIDE7XG5cdFx0XHRsZXQgY2kgPSB0cmkzICsgMjtcblxuXHRcdFx0aWYgKCBpbmRleCApIHtcblxuXHRcdFx0XHRhaSA9IGluZGV4WyBhaSBdO1xuXHRcdFx0XHRiaSA9IGluZGV4WyBiaSBdO1xuXHRcdFx0XHRjaSA9IGluZGV4WyBjaSBdO1xuXG5cdFx0XHR9XG5cblx0XHRcdC8vIHdlIGFkZCB0aGUgc3RyaWRlIGFuZCBvZmZzZXQgaGVyZSBzaW5jZSB3ZSBhY2Nlc3MgdGhlIGFycmF5IGRpcmVjdGx5XG5cdFx0XHQvLyBiZWxvdyBmb3IgdGhlIHNha2Ugb2YgcGVyZm9ybWFuY2Vcblx0XHRcdGlmICggISBub3JtYWxpemVkICkge1xuXG5cdFx0XHRcdGFpID0gYWkgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cdFx0XHRcdGJpID0gYmkgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cdFx0XHRcdGNpID0gY2kgKiBzdHJpZGUgKyBidWZmZXJPZmZzZXQ7XG5cblx0XHRcdH1cblxuXHRcdFx0Zm9yICggbGV0IGVsID0gMDsgZWwgPCAzOyBlbCArKyApIHtcblxuXHRcdFx0XHRsZXQgYSwgYiwgYztcblxuXHRcdFx0XHRpZiAoIG5vcm1hbGl6ZWQgKSB7XG5cblx0XHRcdFx0XHRhID0gcG9zQXR0clsgZ2V0dGVyc1sgZWwgXSBdKCBhaSApO1xuXHRcdFx0XHRcdGIgPSBwb3NBdHRyWyBnZXR0ZXJzWyBlbCBdIF0oIGJpICk7XG5cdFx0XHRcdFx0YyA9IHBvc0F0dHJbIGdldHRlcnNbIGVsIF0gXSggY2kgKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0YSA9IHBvc0FyclsgYWkgKyBlbCBdO1xuXHRcdFx0XHRcdGIgPSBwb3NBcnJbIGJpICsgZWwgXTtcblx0XHRcdFx0XHRjID0gcG9zQXJyWyBjaSArIGVsIF07XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdGxldCBtaW4gPSBhO1xuXHRcdFx0XHRpZiAoIGIgPCBtaW4gKSBtaW4gPSBiO1xuXHRcdFx0XHRpZiAoIGMgPCBtaW4gKSBtaW4gPSBjO1xuXG5cdFx0XHRcdGxldCBtYXggPSBhO1xuXHRcdFx0XHRpZiAoIGIgPiBtYXggKSBtYXggPSBiO1xuXHRcdFx0XHRpZiAoIGMgPiBtYXggKSBtYXggPSBjO1xuXG5cdFx0XHRcdC8vIEluY3JlYXNlIHRoZSBib3VuZHMgc2l6ZSBieSBmbG9hdDMyIGVwc2lsb24gdG8gYXZvaWQgcHJlY2lzaW9uIGVycm9ycyB3aGVuXG5cdFx0XHRcdC8vIGNvbnZlcnRpbmcgdG8gMzIgYml0IGZsb2F0LiBTY2FsZSB0aGUgZXBzaWxvbiBieSB0aGUgc2l6ZSBvZiB0aGUgbnVtYmVycyBiZWluZ1xuXHRcdFx0XHQvLyB3b3JrZWQgd2l0aC5cblx0XHRcdFx0Y29uc3QgaGFsZkV4dGVudHMgPSAoIG1heCAtIG1pbiApIC8gMjtcblx0XHRcdFx0Y29uc3QgZWwyID0gZWwgKiAyO1xuXHRcdFx0XHR0YXJnZXRCdWZmZXJbIGJvdW5kc0luZGV4T2Zmc2V0ICsgZWwyICsgMCBdID0gbWluICsgaGFsZkV4dGVudHM7XG5cdFx0XHRcdHRhcmdldEJ1ZmZlclsgYm91bmRzSW5kZXhPZmZzZXQgKyBlbDIgKyAxIF0gPSBoYWxmRXh0ZW50cyArICggTWF0aC5hYnMoIG1pbiApICsgaGFsZkV4dGVudHMgKSAqIEZMT0FUMzJfRVBTSUxPTjtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRhcmdldEJ1ZmZlcjtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgY29udmVuaWVuY2UgZnVuY3Rpb24gZm9yIHBlcmZvcm1pbmcgYSByYXljYXN0IGJhc2VkIG9uIGEgbWVzaC4gUmVzdWx0cyBhcmUgZm9ybWVkIGxpa2Vcblx0ICogdGhyZWUuanMgcmF5Y2FzdCByZXN1bHRzIGluIHdvcmxkIGZyYW1lLlxuXHQgKlxuXHQgKiBAcGFyYW0ge09iamVjdDNEfSBvYmplY3Rcblx0ICogQHBhcmFtIHtSYXljYXN0ZXJ9IHJheWNhc3RlclxuXHQgKiBAcGFyYW0ge0FycmF5PEludGVyc2VjdGlvbj59IFtpbnRlcnNlY3RzPVtdXVxuXHQgKiBAcmV0dXJucyB7QXJyYXk8SW50ZXJzZWN0aW9uPn1cblx0ICovXG5cdHJheWNhc3RPYmplY3QzRCggb2JqZWN0LCByYXljYXN0ZXIsIGludGVyc2VjdHMgPSBbXSApIHtcblxuXHRcdGNvbnN0IHsgbWF0ZXJpYWwgfSA9IG9iamVjdDtcblx0XHRpZiAoIG1hdGVyaWFsID09PSB1bmRlZmluZWQgKSB7XG5cblx0XHRcdHJldHVybjtcblxuXHRcdH1cblxuXHRcdF9pbnZlcnNlTWF0cml4LmNvcHkoIG9iamVjdC5tYXRyaXhXb3JsZCApLmludmVydCgpO1xuXHRcdF9yYXkuY29weSggcmF5Y2FzdGVyLnJheSApLmFwcGx5TWF0cml4NCggX2ludmVyc2VNYXRyaXggKTtcblxuXHRcdF93b3JsZFNjYWxlLnNldEZyb21NYXRyaXhTY2FsZSggb2JqZWN0Lm1hdHJpeFdvcmxkICk7XG5cdFx0X2RpcmVjdGlvbi5jb3B5KCBfcmF5LmRpcmVjdGlvbiApLm11bHRpcGx5KCBfd29ybGRTY2FsZSApO1xuXG5cdFx0Y29uc3Qgc2NhbGVGYWN0b3IgPSBfZGlyZWN0aW9uLmxlbmd0aCgpO1xuXHRcdGNvbnN0IG5lYXIgPSByYXljYXN0ZXIubmVhciAvIHNjYWxlRmFjdG9yO1xuXHRcdGNvbnN0IGZhciA9IHJheWNhc3Rlci5mYXIgLyBzY2FsZUZhY3RvcjtcblxuXHRcdGlmICggcmF5Y2FzdGVyLmZpcnN0SGl0T25seSA9PT0gdHJ1ZSApIHtcblxuXHRcdFx0bGV0IGhpdCA9IHRoaXMucmF5Y2FzdEZpcnN0KCBfcmF5LCBtYXRlcmlhbCwgbmVhciwgZmFyICk7XG5cdFx0XHRoaXQgPSBjb252ZXJ0UmF5Y2FzdEludGVyc2VjdCggaGl0LCBvYmplY3QsIHJheWNhc3RlciApO1xuXHRcdFx0aWYgKCBoaXQgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBoaXQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0Y29uc3QgaGl0cyA9IHRoaXMucmF5Y2FzdCggX3JheSwgbWF0ZXJpYWwsIG5lYXIsIGZhciApO1xuXHRcdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gaGl0cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGhpdCA9IGNvbnZlcnRSYXljYXN0SW50ZXJzZWN0KCBoaXRzWyBpIF0sIG9iamVjdCwgcmF5Y2FzdGVyICk7XG5cdFx0XHRcdGlmICggaGl0ICkge1xuXG5cdFx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBoaXQgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiBpbnRlcnNlY3RzO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmVmaXQgdGhlIG5vZGUgYm91bmRzIHRvIHRoZSBjdXJyZW50IHRyaWFuZ2xlIHBvc2l0aW9ucy4gVGhpcyBpcyBxdWlja2VyIHRoYW4gcmVnZW5lcmF0aW5nXG5cdCAqIGEgbmV3IEJWSCBidXQgd2lsbCBub3QgYmUgb3B0aW1hbCBhZnRlciBzaWduaWZpY2FudCBjaGFuZ2VzIHRvIHRoZSB2ZXJ0aWNlcy4gYG5vZGVJbmRpY2VzYFxuXHQgKiBpcyBhIHNldCBvZiBub2RlIGluZGljZXMgKHByb3ZpZGVkIGJ5IHRoZSBgc2hhcGVjYXN0YCBmdW5jdGlvbikgdGhhdCBuZWVkIHRvIGJlIHJlZml0XG5cdCAqIGluY2x1ZGluZyBhbGwgaW50ZXJuYWwgbm9kZXMuXG5cdCAqXG5cdCAqIEBwYXJhbSB7U2V0PG51bWJlcj58QXJyYXk8bnVtYmVyPnxudWxsfSBbbm9kZUluZGljZXM9bnVsbF1cblx0ICovXG5cdHJlZml0KCBub2RlSW5kaWNlcyA9IG51bGwgKSB7XG5cblx0XHRjb25zdCByZWZpdEZ1bmMgPSB0aGlzLmluZGlyZWN0ID8gcmVmaXRfaW5kaXJlY3QgOiByZWZpdDtcblx0XHRyZXR1cm4gcmVmaXRGdW5jKCB0aGlzLCBub2RlSW5kaWNlcyApO1xuXG5cdH1cblxuXHQvKiBDb3JlIENhc3QgRnVuY3Rpb25zICovXG5cblx0LyoqXG5cdCAqIFJldHVybnMgYWxsIHJheWNhc3QgdHJpYW5nbGUgaGl0cyBpbiB1bnNvcnRlZCBvcmRlci4gSXQgaXMgZXhwZWN0ZWQgdGhhdCBgcmF5YCBpcyBpbiB0aGVcblx0ICogZnJhbWUgb2YgdGhlIEJWSCBhbHJlYWR5LiBMaWtld2lzZSB0aGUgcmV0dXJuZWQgcmVzdWx0cyBhcmUgYWxzbyBwcm92aWRlZCBpbiB0aGUgbG9jYWxcblx0ICogZnJhbWUgb2YgdGhlIEJWSC4gVGhlIGBzaWRlYCBpZGVudGlmaWVyIGlzIHVzZWQgdG8gZGV0ZXJtaW5lIHRoZSBzaWRlIHRvIGNoZWNrIHdoZW5cblx0ICogcmF5Y2FzdGluZyBvciBhIG1hdGVyaWFsIHdpdGggdGhlIGdpdmVuIHNpZGUgZmllbGQgY2FuIGJlIHBhc3NlZC4gSWYgYW4gYXJyYXkgb2YgbWF0ZXJpYWxzXG5cdCAqIGlzIHByb3ZpZGVkIHRoZW4gaXQgaXMgZXhwZWN0ZWQgdGhhdCB0aGUgZ2VvbWV0cnkgaGFzIGdyb3VwcyBhbmQgdGhlIGFwcHJvcHJpYXRlIG1hdGVyaWFsXG5cdCAqIHNpZGUgaXMgdXNlZCBwZXIgZ3JvdXAuXG5cdCAqXG5cdCAqIE5vdGUgdGhhdCB1bmxpa2UgdGhyZWUuanMnIFJheWNhc3RlciByZXN1bHRzIHRoZSBwb2ludHMgYW5kIGRpc3RhbmNlcyBpbiB0aGUgaW50ZXJzZWN0aW9uc1xuXHQgKiByZXR1cm5lZCBmcm9tIHRoaXMgZnVuY3Rpb24gYXJlIHJlbGF0aXZlIHRvIHRoZSBsb2NhbCBmcmFtZSBvZiB0aGUgTWVzaEJWSC4gV2hlbiB1c2luZyB0aGVcblx0ICogYGFjY2VsZXJhdGVkUmF5Y2FzdGAgZnVuY3Rpb24gYXMgYW4gb3ZlcnJpZGUgZm9yIGBNZXNoLnJheWNhc3RgIHRoZXkgYXJlIHRyYW5zZm9ybWVkIGludG9cblx0ICogd29ybGQgc3BhY2UgdG8gYmUgY29uc2lzdGVudCB3aXRoIHRocmVlJ3MgcmVzdWx0cy5cblx0ICpcblx0ICogQHBhcmFtIHtSYXl9IHJheVxuXHQgKiBAcGFyYW0ge251bWJlcnxNYXRlcmlhbHxBcnJheTxNYXRlcmlhbD59IFttYXRlcmlhbE9yU2lkZT1Gcm9udFNpZGVdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbmVhcj0wXVxuXHQgKiBAcGFyYW0ge251bWJlcn0gW2Zhcj1JbmZpbml0eV1cblx0ICogQHJldHVybnMge0FycmF5PEludGVyc2VjdGlvbj59XG5cdCAqL1xuXHRyYXljYXN0KCByYXksIG1hdGVyaWFsT3JTaWRlID0gRnJvbnRTaWRlLCBuZWFyID0gMCwgZmFyID0gSW5maW5pdHkgKSB7XG5cblx0XHRjb25zdCByb290cyA9IHRoaXMuX3Jvb3RzO1xuXHRcdGNvbnN0IGludGVyc2VjdHMgPSBbXTtcblx0XHRjb25zdCByYXljYXN0RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyByYXljYXN0X2luZGlyZWN0IDogcmF5Y2FzdDtcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSByb290cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRyYXljYXN0RnVuYyggdGhpcywgaSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gaW50ZXJzZWN0cztcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgdGhlIGZpcnN0IHJheWNhc3QgaGl0IGluIHRoZSBtb2RlbC4gVGhpcyBpcyB0eXBpY2FsbHkgbXVjaCBmYXN0ZXIgdGhhbiByZXR1cm5pbmdcblx0ICogYWxsIGhpdHMuIFNlZSBgcmF5Y2FzdGAgZm9yIGluZm9ybWF0aW9uIG9uIHRoZSBzaWRlIGFuZCBtYXRlcmlhbCBvcHRpb25zIGFzIHdlbGwgYXMgdGhlXG5cdCAqIGZyYW1lIG9mIHRoZSByZXR1cm5lZCBpbnRlcnNlY3Rpb25zLlxuXHQgKlxuXHQgKiBAcGFyYW0ge1JheX0gcmF5XG5cdCAqIEBwYXJhbSB7bnVtYmVyfE1hdGVyaWFsfEFycmF5PE1hdGVyaWFsPn0gW21hdGVyaWFsT3JTaWRlPUZyb250U2lkZV1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFtuZWFyPTBdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbZmFyPUluZmluaXR5XVxuXHQgKiBAcmV0dXJucyB7SW50ZXJzZWN0aW9ufG51bGx9XG5cdCAqL1xuXHRyYXljYXN0Rmlyc3QoIHJheSwgbWF0ZXJpYWxPclNpZGUgPSBGcm9udFNpZGUsIG5lYXIgPSAwLCBmYXIgPSBJbmZpbml0eSApIHtcblxuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0bGV0IGNsb3Nlc3RSZXN1bHQgPSBudWxsO1xuXG5cdFx0Y29uc3QgcmF5Y2FzdEZpcnN0RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyByYXljYXN0Rmlyc3RfaW5kaXJlY3QgOiByYXljYXN0Rmlyc3Q7XG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgcmVzdWx0ID0gcmF5Y2FzdEZpcnN0RnVuYyggdGhpcywgaSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cdFx0XHRpZiAoIHJlc3VsdCAhPSBudWxsICYmICggY2xvc2VzdFJlc3VsdCA9PSBudWxsIHx8IHJlc3VsdC5kaXN0YW5jZSA8IGNsb3Nlc3RSZXN1bHQuZGlzdGFuY2UgKSApIHtcblxuXHRcdFx0XHRjbG9zZXN0UmVzdWx0ID0gcmVzdWx0O1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gY2xvc2VzdFJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIFJldHVybnMgd2hldGhlciBvciBub3QgdGhlIG1lc2ggaW50ZXJzZWN0cyB0aGUgZ2l2ZW4gZ2VvbWV0cnkuXG5cdCAqXG5cdCAqIFRoZSBgZ2VvbWV0cnlUb0J2aGAgcGFyYW1ldGVyIGlzIHRoZSB0cmFuc2Zvcm0gb2YgdGhlIGdlb21ldHJ5IGluIHRoZSBCVkgncyBsb2NhbCBmcmFtZS5cblx0ICpcblx0ICogUGVyZm9ybWFuY2UgaW1wcm92ZXMgY29uc2lkZXJhYmx5IGlmIHRoZSBwcm92aWRlZCBnZW9tZXRyeSBhbHNvIGhhcyBhIGBib3VuZHNUcmVlYC5cblx0ICpcblx0ICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gb3RoZXJHZW9tZXRyeVxuXHQgKiBAcGFyYW0ge01hdHJpeDR9IGdlb21ldHJ5VG9CdmggLSBUcmFuc2Zvcm0gb2YgYG90aGVyR2VvbWV0cnlgIGludG8gdGhlIGxvY2FsIHNwYWNlIG9mXG5cdCAqICAgdGhpcyBCVkguXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0aW50ZXJzZWN0c0dlb21ldHJ5KCBvdGhlckdlb21ldHJ5LCBnZW9tVG9NZXNoICkge1xuXG5cdFx0bGV0IHJlc3VsdCA9IGZhbHNlO1xuXHRcdGNvbnN0IHJvb3RzID0gdGhpcy5fcm9vdHM7XG5cdFx0Y29uc3QgaW50ZXJzZWN0c0dlb21ldHJ5RnVuYyA9IHRoaXMuaW5kaXJlY3QgPyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgOiBpbnRlcnNlY3RzR2VvbWV0cnk7XG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0cmVzdWx0ID0gaW50ZXJzZWN0c0dlb21ldHJ5RnVuYyggdGhpcywgaSwgb3RoZXJHZW9tZXRyeSwgZ2VvbVRvTWVzaCApO1xuXG5cdFx0XHRpZiAoIHJlc3VsdCApIHtcblxuXHRcdFx0XHRicmVhaztcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgZ2VuZXJhbGl6ZWQgY2FzdCBmdW5jdGlvbiB0aGF0IGNhbiBiZSB1c2VkIHRvIGltcGxlbWVudCBpbnRlcnNlY3Rpb24gbG9naWMgZm9yIGN1c3RvbVxuXHQgKiBzaGFwZXMuIFRoaXMgaXMgdXNlZCBpbnRlcm5hbGx5IGZvciBgaW50ZXJzZWN0c0JveGAsIGBpbnRlcnNlY3RzU3BoZXJlYCwgYW5kIG1vcmUuIFRoZVxuXHQgKiBmdW5jdGlvbiByZXR1cm5zIGFzIHNvb24gYXMgYSB0cmlhbmdsZSBoYXMgYmVlbiByZXBvcnRlZCBhcyBpbnRlcnNlY3RlZCBhbmQgcmV0dXJucyBgdHJ1ZWBcblx0ICogaWYgYSB0cmlhbmdsZSBoYXMgYmVlbiBpbnRlcnNlY3RlZC5cblx0ICpcblx0ICogQHBhcmFtIHtPYmplY3R9IGNhbGxiYWNrc1xuXHQgKiBAcGFyYW0ge0ludGVyc2VjdHNCb3VuZHNDYWxsYmFja30gY2FsbGJhY2tzLmludGVyc2VjdHNCb3VuZHNcblx0ICogQHBhcmFtIHtJbnRlcnNlY3RzVHJpYW5nbGVDYWxsYmFja30gW2NhbGxiYWNrcy5pbnRlcnNlY3RzVHJpYW5nbGVdXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1JhbmdlQ2FsbGJhY2t9IFtjYWxsYmFja3MuaW50ZXJzZWN0c1JhbmdlXVxuXHQgKiBAcGFyYW0ge0JvdW5kc1RyYXZlcnNlT3JkZXJDYWxsYmFja30gW2NhbGxiYWNrcy5ib3VuZHNUcmF2ZXJzZU9yZGVyXVxuXHQgKiBAcmV0dXJucyB7Ym9vbGVhbn1cblx0ICovXG5cdHNoYXBlY2FzdCggY2FsbGJhY2tzICkge1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUgPSBFeHRlbmRlZFRyaWFuZ2xlUG9vbC5nZXRQcmltaXRpdmUoKTtcblx0XHRjb25zdCByZXN1bHQgPSBzdXBlci5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdC4uLmNhbGxiYWNrcyxcblx0XHRcdFx0aW50ZXJzZWN0c1ByaW1pdGl2ZTogY2FsbGJhY2tzLmludGVyc2VjdHNUcmlhbmdsZSxcblx0XHRcdFx0c2NyYXRjaFByaW1pdGl2ZTogdHJpYW5nbGUsXG5cblx0XHRcdFx0Ly8gVE9ETzogaXMgdGhlIHBlcmZvcm1hbmNlIHNpZ25pZmljYW50IGVub3VnaCBmb3IgdGhlIGFkZGVkIGNvbXBsZXhpdHkgaGVyZT9cblx0XHRcdFx0Ly8gY2FuIHdlIGp1c3QgdXNlIG9uZSBmdW5jdGlvbj9cblx0XHRcdFx0aXRlcmF0ZTogdGhpcy5pbmRpcmVjdCA/IGl0ZXJhdGVPdmVyVHJpYW5nbGVzX2luZGlyZWN0IDogaXRlcmF0ZU92ZXJUcmlhbmdsZXMsXG5cdFx0XHR9XG5cdFx0KTtcblx0XHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZSApO1xuXG5cdFx0cmV0dXJuIHJlc3VsdDtcblxuXHR9XG5cblx0LyoqXG5cdCAqIEEgZ2VuZXJhbGl6ZWQgY2FzdCBmdW5jdGlvbiB0aGF0IHRyYXZlcnNlcyB0d28gQlZIIHN0cnVjdHVyZXMgc2ltdWx0YW5lb3VzbHkgdG8gcGVyZm9ybVxuXHQgKiBpbnRlcnNlY3Rpb24gdGVzdHMgYmV0d2VlbiB0aGVtLiBUaGlzIGlzIHVzZWQgaW50ZXJuYWxseSBieSBgaW50ZXJzZWN0c0dlb21ldHJ5YC4gVGhlXG5cdCAqIGZ1bmN0aW9uIHJldHVybnMgYHRydWVgIGFzIHNvb24gYXMgYSB0cmlhbmdsZSBwYWlyIGhhcyBiZWVuIHJlcG9ydGVkIGFzIGludGVyc2VjdGVkIGJ5XG5cdCAqIHRoZSBjYWxsYmFja3MuXG5cdCAqXG5cdCAqIGBtYXRyaXhUb0xvY2FsYCBpcyBhIE1hdHJpeDQgdGhhdCB0cmFuc2Zvcm1zIGBvdGhlckJ2aGAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqIFRoZSBvdGhlciBCVkgncyB0cmlhbmdsZXMgYXJlIHRyYW5zZm9ybWVkIGJ5IHRoaXMgbWF0cml4IGJlZm9yZSBpbnRlcnNlY3Rpb24gdGVzdHMuXG5cdCAqXG5cdCAqIEBwYXJhbSB7TWVzaEJWSH0gb3RoZXJCdmhcblx0ICogQHBhcmFtIHtNYXRyaXg0fSBtYXRyaXhUb0xvY2FsIC0gVHJhbnNmb3JtcyBgb3RoZXJCdmhgIGludG8gdGhlIGxvY2FsIHNwYWNlIG9mIHRoaXMgQlZILlxuXHQgKiBAcGFyYW0ge09iamVjdH0gY2FsbGJhY2tzXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1Jhbmdlc0NhbGxiYWNrfSBbY2FsbGJhY2tzLmludGVyc2VjdHNSYW5nZXNdXG5cdCAqIEBwYXJhbSB7SW50ZXJzZWN0c1RyaWFuZ2xlc0NhbGxiYWNrfSBbY2FsbGJhY2tzLmludGVyc2VjdHNUcmlhbmdsZXNdXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0YnZoY2FzdCggb3RoZXJCdmgsIG1hdHJpeFRvTG9jYWwsIGNhbGxiYWNrcyApIHtcblxuXHRcdGxldCB7XG5cdFx0XHRpbnRlcnNlY3RzUmFuZ2VzLFxuXHRcdFx0aW50ZXJzZWN0c1RyaWFuZ2xlcyxcblx0XHR9ID0gY2FsbGJhY2tzO1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUxID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdFx0Y29uc3QgaW5kZXhBdHRyMSA9IHRoaXMuZ2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3QgcG9zaXRpb25BdHRyMSA9IHRoaXMuZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0XHRjb25zdCBhc3NpZ25UcmlhbmdsZTEgPSB0aGlzLmluZGlyZWN0ID9cblx0XHRcdGkxID0+IHtcblxuXG5cdFx0XHRcdGNvbnN0IHRpID0gdGhpcy5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTEgKTtcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMSwgdGkgKiAzLCBpbmRleEF0dHIxLCBwb3NpdGlvbkF0dHIxICk7XG5cblx0XHRcdH0gOlxuXHRcdFx0aTEgPT4ge1xuXG5cdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZTEsIGkxICogMywgaW5kZXhBdHRyMSwgcG9zaXRpb25BdHRyMSApO1xuXG5cdFx0XHR9O1xuXG5cdFx0Y29uc3QgdHJpYW5nbGUyID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdFx0Y29uc3QgaW5kZXhBdHRyMiA9IG90aGVyQnZoLmdlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IHBvc2l0aW9uQXR0cjIgPSBvdGhlckJ2aC5nZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRcdGNvbnN0IGFzc2lnblRyaWFuZ2xlMiA9IG90aGVyQnZoLmluZGlyZWN0ID9cblx0XHRcdGkyID0+IHtcblxuXHRcdFx0XHRjb25zdCB0aTIgPSBvdGhlckJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTIgKTtcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgdGkyICogMywgaW5kZXhBdHRyMiwgcG9zaXRpb25BdHRyMiApO1xuXG5cdFx0XHR9IDpcblx0XHRcdGkyID0+IHtcblxuXHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiAqIDMsIGluZGV4QXR0cjIsIHBvc2l0aW9uQXR0cjIgKTtcblxuXHRcdFx0fTtcblxuXHRcdC8vIGdlbmVyYXRlIHRyaWFuZ2xlIGNhbGxiYWNrIGlmIG5lZWRlZFxuXHRcdGlmICggaW50ZXJzZWN0c1RyaWFuZ2xlcyApIHtcblxuXHRcdFx0aWYgKCAhICggb3RoZXJCdmggaW5zdGFuY2VvZiBNZXNoQlZIICkgKSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnTWVzaEJWSDogXCJpbnRlcnNlY3RzVHJpYW5nbGVzXCIgY2FsbGJhY2sgY2FuIG9ubHkgYmUgdXNlZCB3aXRoIGFub3RoZXIgTWVzaEJWSC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0Y29uc3QgaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXMgPSAoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApID0+IHtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSBvZmZzZXQyLCBsMiA9IG9mZnNldDIgKyBjb3VudDI7IGkyIDwgbDI7IGkyICsrICkge1xuXG5cdFx0XHRcdFx0YXNzaWduVHJpYW5nbGUyKCBpMiApO1xuXG5cdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBtYXRyaXhUb0xvY2FsICk7XG5cdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdGZvciAoIGxldCBpMSA9IG9mZnNldDEsIGwxID0gb2Zmc2V0MSArIGNvdW50MTsgaTEgPCBsMTsgaTEgKysgKSB7XG5cblx0XHRcdFx0XHRcdGFzc2lnblRyaWFuZ2xlMSggaTEgKTtcblxuXHRcdFx0XHRcdFx0dHJpYW5nbGUxLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0aWYgKCBpbnRlcnNlY3RzVHJpYW5nbGVzKCB0cmlhbmdsZTEsIHRyaWFuZ2xlMiwgaTEsIGkyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApICkge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fTtcblxuXHRcdFx0aWYgKCBpbnRlcnNlY3RzUmFuZ2VzICkge1xuXG5cdFx0XHRcdGNvbnN0IG9yaWdpbmFsSW50ZXJzZWN0c1JhbmdlcyA9IGludGVyc2VjdHNSYW5nZXM7XG5cdFx0XHRcdGludGVyc2VjdHNSYW5nZXMgPSBmdW5jdGlvbiAoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApIHtcblxuXHRcdFx0XHRcdGlmICggISBvcmlnaW5hbEludGVyc2VjdHNSYW5nZXMoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXMoIG9mZnNldDEsIGNvdW50MSwgb2Zmc2V0MiwgY291bnQyLCBkZXB0aDEsIG5vZGVJbmRleDEsIGRlcHRoMiwgbm9kZUluZGV4MiApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0fTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2VzID0gaXRlcmF0ZU92ZXJEb3VibGVUcmlhbmdsZXM7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiBzdXBlci5idmhjYXN0KCBvdGhlckJ2aCwgbWF0cml4VG9Mb2NhbCwgeyBpbnRlcnNlY3RzUmFuZ2VzIH0gKTtcblxuXHR9XG5cblxuXHQvKiBEZXJpdmVkIENhc3QgRnVuY3Rpb25zICovXG5cblx0LyoqXG5cdCAqIFJldHVybnMgd2hldGhlciBvciBub3QgdGhlIG1lc2ggaW50ZXJzZWN0cyB0aGUgZ2l2ZW4gYm94LlxuXHQgKlxuXHQgKiBUaGUgYGJveFRvQnZoYCBwYXJhbWV0ZXIgaXMgdGhlIHRyYW5zZm9ybSBvZiB0aGUgYm94IGluIHRoZSBtZXNoZXMgZnJhbWUuXG5cdCAqXG5cdCAqIEBwYXJhbSB7Qm94M30gYm94XG5cdCAqIEBwYXJhbSB7TWF0cml4NH0gYm94VG9CdmggLSBUcmFuc2Zvcm0gb2YgdGhlIGJveCBpbiB0aGUgbG9jYWwgc3BhY2Ugb2YgdGhpcyBCVkguXG5cdCAqIEByZXR1cm5zIHtib29sZWFufVxuXHQgKi9cblx0aW50ZXJzZWN0c0JveCggYm94LCBib3hUb01lc2ggKSB7XG5cblx0XHRfb2JiLnNldCggYm94Lm1pbiwgYm94Lm1heCwgYm94VG9NZXNoICk7XG5cdFx0X29iYi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0XHRyZXR1cm4gdGhpcy5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBfb2JiLmludGVyc2VjdHNCb3goIGJveCApLFxuXHRcdFx0XHRpbnRlcnNlY3RzVHJpYW5nbGU6IHRyaSA9PiBfb2JiLmludGVyc2VjdHNUcmlhbmdsZSggdHJpIClcblx0XHRcdH1cblx0XHQpO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmV0dXJucyB3aGV0aGVyIG9yIG5vdCB0aGUgbWVzaCBpbnRlcnNlY3RzIHRoZSBnaXZlbiBzcGhlcmUuXG5cdCAqXG5cdCAqIEBwYXJhbSB7U3BoZXJlfSBzcGhlcmVcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRpbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKSB7XG5cblx0XHRyZXR1cm4gdGhpcy5zaGFwZWNhc3QoXG5cdFx0XHR7XG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBzcGhlcmUuaW50ZXJzZWN0c0JveCggYm94ICksXG5cdFx0XHRcdGludGVyc2VjdHNUcmlhbmdsZTogdHJpID0+IHRyaS5pbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKVxuXHRcdFx0fVxuXHRcdCk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBDb21wdXRlcyB0aGUgY2xvc2VzdCBkaXN0YW5jZSBmcm9tIHRoZSBnZW9tZXRyeSB0byB0aGUgbWVzaCBhbmQgcHV0cyB0aGUgY2xvc2VzdCBwb2ludCBvblxuXHQgKiB0aGUgbWVzaCBpbiBgdGFyZ2V0MWAgKGluIHRoZSBmcmFtZSBvZiB0aGUgQlZIKSBhbmQgdGhlIGNsb3Nlc3QgcG9pbnQgb24gdGhlIG90aGVyXG5cdCAqIGdlb21ldHJ5IGluIGB0YXJnZXQyYCAoaW4gdGhlIGdlb21ldHJ5IGZyYW1lKS4gSWYgYHRhcmdldDFgIGlzIG5vdCBwcm92aWRlZCBhIG5ldyBPYmplY3Rcblx0ICogaXMgY3JlYXRlZCBhbmQgcmV0dXJuZWQgZnJvbSB0aGUgZnVuY3Rpb24uXG5cdCAqXG5cdCAqIFRoZSBgZ2VvbWV0cnlUb0J2aGAgcGFyYW1ldGVyIGlzIHRoZSB0cmFuc2Zvcm0gb2YgdGhlIGdlb21ldHJ5IGluIHRoZSBCVkgncyBsb2NhbCBmcmFtZS5cblx0ICpcblx0ICogSWYgYSBwb2ludCBpcyBmb3VuZCB0aGF0IGlzIGNsb3NlciB0aGFuIGBtaW5UaHJlc2hvbGRgIHRoZW4gdGhlIGZ1bmN0aW9uIHdpbGwgcmV0dXJuIHRoYXRcblx0ICogcmVzdWx0IGVhcmx5LiBBbnkgdHJpYW5nbGVzIG9yIHBvaW50cyBvdXRzaWRlIG9mIGBtYXhUaHJlc2hvbGRgIGFyZSBpZ25vcmVkLiBJZiBubyBwb2ludFxuXHQgKiBpcyBmb3VuZCB3aXRoaW4gdGhlIG1pbiAvIG1heCB0aHJlc2hvbGRzIHRoZW4gYG51bGxgIGlzIHJldHVybmVkIGFuZCB0aGUgdGFyZ2V0IG9iamVjdHNcblx0ICogYXJlIG5vdCBtb2RpZmllZC5cblx0ICpcblx0ICogVGhlIHJldHVybmVkIGZhY2VJbmRleCBpbiBgdGFyZ2V0MWAgYW5kIGB0YXJnZXQyYCBjYW4gYmUgdXNlZCB3aXRoIHRoZSBzdGFuZGFsb25lIGZ1bmN0aW9uXG5cdCAqIGBnZXRUcmlhbmdsZUhpdFBvaW50SW5mb2AgdG8gb2J0YWluIG1vcmUgaW5mb3JtYXRpb24gbGlrZSBVViBjb29yZGluYXRlcywgdHJpYW5nbGUgbm9ybWFsXG5cdCAqIGFuZCBtYXRlcmlhbEluZGV4LlxuXHQgKlxuXHQgKiBAbm90ZSBUaGlzIGZ1bmN0aW9uIGNhbiBiZSB2ZXJ5IHNsb3cgaWYgYGdlb21ldHJ5YCBkb2VzIG5vdCBoYXZlIGEgYGdlb21ldHJ5LmJvdW5kc1RyZWVgXG5cdCAqIGNvbXB1dGVkLlxuXHQgKlxuXHQgKiBAcGFyYW0ge0J1ZmZlckdlb21ldHJ5fSBvdGhlckdlb21ldHJ5XG5cdCAqIEBwYXJhbSB7TWF0cml4NH0gZ2VvbWV0cnlUb0J2aCAtIFRyYW5zZm9ybSBvZiBgb3RoZXJHZW9tZXRyeWAgaW50byB0aGUgbG9jYWwgc3BhY2Ugb2Zcblx0ICogICB0aGlzIEJWSC5cblx0ICogQHBhcmFtIHtIaXRQb2ludEluZm99IFt0YXJnZXQxPXt9XVxuXHQgKiBAcGFyYW0ge0hpdFBvaW50SW5mb30gW3RhcmdldDI9e31dXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbWluVGhyZXNob2xkPTBdXG5cdCAqIEBwYXJhbSB7bnVtYmVyfSBbbWF4VGhyZXNob2xkPUluZmluaXR5XVxuXHQgKiBAcmV0dXJucyB7SGl0UG9pbnRJbmZvfG51bGx9XG5cdCAqL1xuXHRjbG9zZXN0UG9pbnRUb0dlb21ldHJ5KCBvdGhlckdlb21ldHJ5LCBnZW9tZXRyeVRvQnZoLCB0YXJnZXQxID0geyB9LCB0YXJnZXQyID0geyB9LCBtaW5UaHJlc2hvbGQgPSAwLCBtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSApIHtcblxuXHRcdGNvbnN0IGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlGdW5jID0gdGhpcy5pbmRpcmVjdCA/IGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QgOiBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5O1xuXHRcdHJldHVybiBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5RnVuYyhcblx0XHRcdHRoaXMsXG5cdFx0XHRvdGhlckdlb21ldHJ5LFxuXHRcdFx0Z2VvbWV0cnlUb0J2aCxcblx0XHRcdHRhcmdldDEsXG5cdFx0XHR0YXJnZXQyLFxuXHRcdFx0bWluVGhyZXNob2xkLFxuXHRcdFx0bWF4VGhyZXNob2xkLFxuXHRcdCk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBDb21wdXRlcyB0aGUgY2xvc2VzdCBkaXN0YW5jZSBmcm9tIHRoZSBwb2ludCB0byB0aGUgbWVzaCBhbmQgZ2l2ZXMgYWRkaXRpb25hbCBpbmZvcm1hdGlvblxuXHQgKiBpbiBgdGFyZ2V0YC4gVGhlIHRhcmdldCBjYW4gYmUgbGVmdCB1bmRlZmluZWQgdG8gZGVmYXVsdCB0byBhIG5ldyBvYmplY3Qgd2hpY2ggaXNcblx0ICogdWx0aW1hdGVseSByZXR1cm5lZCBieSB0aGUgZnVuY3Rpb24uXG5cdCAqXG5cdCAqIElmIGEgcG9pbnQgaXMgZm91bmQgdGhhdCBpcyBjbG9zZXIgdGhhbiBgbWluVGhyZXNob2xkYCB0aGVuIHRoZSBmdW5jdGlvbiB3aWxsIHJldHVybiB0aGF0XG5cdCAqIHJlc3VsdCBlYXJseS4gQW55IHRyaWFuZ2xlcyBvciBwb2ludHMgb3V0c2lkZSBvZiBgbWF4VGhyZXNob2xkYCBhcmUgaWdub3JlZC4gSWYgbm8gcG9pbnRcblx0ICogaXMgZm91bmQgd2l0aGluIHRoZSBtaW4gLyBtYXggdGhyZXNob2xkcyB0aGVuIGBudWxsYCBpcyByZXR1cm5lZCBhbmQgdGhlIGB0YXJnZXRgIG9iamVjdFxuXHQgKiBpcyBub3QgbW9kaWZpZWQuXG5cdCAqXG5cdCAqIFRoZSByZXR1cm5lZCBmYWNlSW5kZXggY2FuIGJlIHVzZWQgd2l0aCB0aGUgc3RhbmRhbG9uZSBmdW5jdGlvbiBgZ2V0VHJpYW5nbGVIaXRQb2ludEluZm9gXG5cdCAqIHRvIG9idGFpbiBtb3JlIGluZm9ybWF0aW9uIGxpa2UgVVYgY29vcmRpbmF0ZXMsIHRyaWFuZ2xlIG5vcm1hbCBhbmQgbWF0ZXJpYWxJbmRleC5cblx0ICpcblx0ICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludFxuXHQgKiBAcGFyYW0ge0hpdFBvaW50SW5mb30gW3RhcmdldD17fV1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFttaW5UaHJlc2hvbGQ9MF1cblx0ICogQHBhcmFtIHtudW1iZXJ9IFttYXhUaHJlc2hvbGQ9SW5maW5pdHldXG5cdCAqIEByZXR1cm5zIHtIaXRQb2ludEluZm98bnVsbH1cblx0ICovXG5cdGNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0YXJnZXQgPSB7IH0sIG1pblRocmVzaG9sZCA9IDAsIG1heFRocmVzaG9sZCA9IEluZmluaXR5ICkge1xuXG5cdFx0cmV0dXJuIGNsb3Nlc3RQb2ludFRvUG9pbnQoXG5cdFx0XHR0aGlzLFxuXHRcdFx0cG9pbnQsXG5cdFx0XHR0YXJnZXQsXG5cdFx0XHRtaW5UaHJlc2hvbGQsXG5cdFx0XHRtYXhUaHJlc2hvbGQsXG5cdFx0KTtcblxuXHR9XG5cbn1cbiIsICIvKiogQGltcG9ydCB7IEJveDMsIFRyaWFuZ2xlIH0gZnJvbSAndGhyZWUnICovXG5pbXBvcnQgeyBWZWN0b3IzLCBNYXRyaXg0LCBMaW5lMyB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IFNlcGFyYXRpbmdBeGlzQm91bmRzIH0gZnJvbSAnLi9TZXBhcmF0aW5nQXhpc0JvdW5kcy5qcyc7XG5pbXBvcnQgeyBFeHRlbmRlZFRyaWFuZ2xlIH0gZnJvbSAnLi9FeHRlbmRlZFRyaWFuZ2xlLmpzJztcbmltcG9ydCB7IGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50IH0gZnJvbSAnLi9NYXRoVXRpbGl0aWVzLmpzJztcblxuLyoqXG4gKiBBbiBvcmllbnRlZCB2ZXJzaW9uIG9mIHRocmVlLmpzJyBCb3gzIGNsYXNzLiBBIHZhcmlldHkgb2YgZGVyaXZhdGl2ZSB2YWx1ZXMgYXJlIGNhY2hlZCBvbiB0aGVcbiAqIG9iamVjdCB0byBhY2NlbGVyYXRlIHRoZSBpbnRlcnNlY3Rpb24gZnVuY3Rpb25zLiBgLm5lZWRzVXBkYXRlYCBtdXN0IGJlIHNldCB0byB0cnVlIHdoZW5cbiAqIG1vZGlmeWluZyB0aGUgYm94IHBhcmFtZXRlcnMuXG4gKlxuICogQHBhcmFtIHtWZWN0b3IzfSBbbWluXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbbWF4XVxuICogQHBhcmFtIHtNYXRyaXg0fSBbbWF0cml4XVxuICovXG5leHBvcnQgY2xhc3MgT3JpZW50ZWRCb3gge1xuXG5cdGNvbnN0cnVjdG9yKCBtaW4sIG1heCwgbWF0cml4ICkge1xuXG5cdFx0dGhpcy5pc09yaWVudGVkQm94ID0gdHJ1ZTtcblxuXHRcdC8qKiBAdHlwZSB7VmVjdG9yM30gKi9cblx0XHR0aGlzLm1pbiA9IG5ldyBWZWN0b3IzKCk7XG5cblx0XHQvKiogQHR5cGUge1ZlY3RvcjN9ICovXG5cdFx0dGhpcy5tYXggPSBuZXcgVmVjdG9yMygpO1xuXG5cdFx0LyoqXG5cdFx0ICogTWF0cml4IHRyYW5zZm9ybWF0aW9uIGFwcGxpZWQgdG8gdGhlIGJveC5cblx0XHQgKiBAdHlwZSB7TWF0cml4NH1cblx0XHQgKi9cblx0XHR0aGlzLm1hdHJpeCA9IG5ldyBNYXRyaXg0KCk7XG5cdFx0dGhpcy5pbnZNYXRyaXggPSBuZXcgTWF0cml4NCgpO1xuXHRcdHRoaXMucG9pbnRzID0gbmV3IEFycmF5KCA4ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFZlY3RvcjMoKSApO1xuXHRcdHRoaXMuc2F0QXhlcyA9IG5ldyBBcnJheSggMyApLmZpbGwoKS5tYXAoICgpID0+IG5ldyBWZWN0b3IzKCkgKTtcblx0XHR0aGlzLnNhdEJvdW5kcyA9IG5ldyBBcnJheSggMyApLmZpbGwoKS5tYXAoICgpID0+IG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpICk7XG5cdFx0dGhpcy5hbGlnbmVkU2F0Qm91bmRzID0gbmV3IEFycmF5KCAzICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCkgKTtcblx0XHQvKipcblx0XHQgKiBJbmRpY2F0ZXMgdGhhdCB0aGUgYm91bmRpbmcgYm94IGZpZWxkcyBoYXZlIGNoYW5nZWQgc28gY2FjaGVkIHZhcmlhYmxlcyB0byBhY2NlbGVyYXRlXG5cdFx0ICogb3RoZXIgZnVuY3Rpb24gZXhlY3V0aW9uIGNhbiBiZSB1cGRhdGVkLiBNdXN0IGJlIHNldCB0byB0cnVlIGFmdGVyIG1vZGlmeWluZyB0aGVcblx0XHQgKiBvcmllbnRlZCBib3ggYG1pbmAsIGBtYXhgLCBgbWF0cml4YCBmaWVsZHMuXG5cdFx0ICogQHR5cGUge2Jvb2xlYW59XG5cdFx0ICovXG5cdFx0dGhpcy5uZWVkc1VwZGF0ZSA9IGZhbHNlO1xuXG5cdFx0aWYgKCBtaW4gKSB0aGlzLm1pbi5jb3B5KCBtaW4gKTtcblx0XHRpZiAoIG1heCApIHRoaXMubWF4LmNvcHkoIG1heCApO1xuXHRcdGlmICggbWF0cml4ICkgdGhpcy5tYXRyaXguY29weSggbWF0cml4ICk7XG5cblx0fVxuXG5cdC8qKlxuXHQgKiBTZXRzIHRoZSBvcmllbnRlZCBib3ggcGFyYW1ldGVycy5cblx0ICogQHBhcmFtIHtWZWN0b3IzfSBtaW5cblx0ICogQHBhcmFtIHtWZWN0b3IzfSBtYXhcblx0ICogQHBhcmFtIHtNYXRyaXg0fSBtYXRyaXhcblx0ICovXG5cdHNldCggbWluLCBtYXgsIG1hdHJpeCApIHtcblxuXHRcdHRoaXMubWluLmNvcHkoIG1pbiApO1xuXHRcdHRoaXMubWF4LmNvcHkoIG1heCApO1xuXHRcdHRoaXMubWF0cml4LmNvcHkoIG1hdHJpeCApO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxuXHRjb3B5KCBvdGhlciApIHtcblxuXHRcdHRoaXMubWluLmNvcHkoIG90aGVyLm1pbiApO1xuXHRcdHRoaXMubWF4LmNvcHkoIG90aGVyLm1heCApO1xuXHRcdHRoaXMubWF0cml4LmNvcHkoIG90aGVyLm1hdHJpeCApO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxufVxuXG5PcmllbnRlZEJveC5wcm90b3R5cGUudXBkYXRlID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0cmV0dXJuIGZ1bmN0aW9uIHVwZGF0ZSgpIHtcblxuXHRcdGNvbnN0IG1hdHJpeCA9IHRoaXMubWF0cml4O1xuXHRcdGNvbnN0IG1pbiA9IHRoaXMubWluO1xuXHRcdGNvbnN0IG1heCA9IHRoaXMubWF4O1xuXG5cdFx0Y29uc3QgcG9pbnRzID0gdGhpcy5wb2ludHM7XG5cdFx0Zm9yICggbGV0IHggPSAwOyB4IDw9IDE7IHggKysgKSB7XG5cblx0XHRcdGZvciAoIGxldCB5ID0gMDsgeSA8PSAxOyB5ICsrICkge1xuXG5cdFx0XHRcdGZvciAoIGxldCB6ID0gMDsgeiA8PSAxOyB6ICsrICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgaSA9ICggKCAxIDw8IDAgKSAqIHggKSB8ICggKCAxIDw8IDEgKSAqIHkgKSB8ICggKCAxIDw8IDIgKSAqIHogKTtcblx0XHRcdFx0XHRjb25zdCB2ID0gcG9pbnRzWyBpIF07XG5cdFx0XHRcdFx0di54ID0geCA/IG1heC54IDogbWluLng7XG5cdFx0XHRcdFx0di55ID0geSA/IG1heC55IDogbWluLnk7XG5cdFx0XHRcdFx0di56ID0geiA/IG1heC56IDogbWluLno7XG5cblx0XHRcdFx0XHR2LmFwcGx5TWF0cml4NCggbWF0cml4ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMgPSB0aGlzLnNhdEJvdW5kcztcblx0XHRjb25zdCBzYXRBeGVzID0gdGhpcy5zYXRBeGVzO1xuXHRcdGNvbnN0IG1pblZlYyA9IHBvaW50c1sgMCBdO1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IGF4aXMgPSBzYXRBeGVzWyBpIF07XG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kc1sgaSBdO1xuXHRcdFx0Y29uc3QgaW5kZXggPSAxIDw8IGk7XG5cdFx0XHRjb25zdCBwaSA9IHBvaW50c1sgaW5kZXggXTtcblxuXHRcdFx0YXhpcy5zdWJWZWN0b3JzKCBtaW5WZWMsIHBpICk7XG5cdFx0XHRzYi5zZXRGcm9tUG9pbnRzKCBheGlzLCBwb2ludHMgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGFsaWduZWRTYXRCb3VuZHMgPSB0aGlzLmFsaWduZWRTYXRCb3VuZHM7XG5cdFx0YWxpZ25lZFNhdEJvdW5kc1sgMCBdLnNldEZyb21Qb2ludHNGaWVsZCggcG9pbnRzLCAneCcgKTtcblx0XHRhbGlnbmVkU2F0Qm91bmRzWyAxIF0uc2V0RnJvbVBvaW50c0ZpZWxkKCBwb2ludHMsICd5JyApO1xuXHRcdGFsaWduZWRTYXRCb3VuZHNbIDIgXS5zZXRGcm9tUG9pbnRzRmllbGQoIHBvaW50cywgJ3onICk7XG5cblx0XHR0aGlzLmludk1hdHJpeC5jb3B5KCB0aGlzLm1hdHJpeCApLmludmVydCgpO1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSBmYWxzZTtcblxuXHR9O1xuXG59ICkoKTtcblxuLyoqXG4gKiBSZXR1cm5zIHRydWUgaWYgaW50ZXJzZWN0aW5nIHdpdGggdGhlIHByb3ZpZGVkIGJveC5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtCb3gzfSBib3hcbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5PcmllbnRlZEJveC5wcm90b3R5cGUuaW50ZXJzZWN0c0JveCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IGFhYmJCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBpbnRlcnNlY3RzQm94KCBib3ggKSB7XG5cblx0XHQvLyBUT0RPOiBzaG91bGQgdGhpcyBiZSBkb2luZyBTQVQgYWdhaW5zdCB0aGUgQUFCQj9cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBtaW4gPSBib3gubWluO1xuXHRcdGNvbnN0IG1heCA9IGJveC5tYXg7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlcyA9IHRoaXMuc2F0QXhlcztcblx0XHRjb25zdCBhbGlnbmVkU2F0Qm91bmRzID0gdGhpcy5hbGlnbmVkU2F0Qm91bmRzO1xuXG5cdFx0YWFiYkJvdW5kcy5taW4gPSBtaW4ueDtcblx0XHRhYWJiQm91bmRzLm1heCA9IG1heC54O1xuXHRcdGlmICggYWxpZ25lZFNhdEJvdW5kc1sgMCBdLmlzU2VwYXJhdGVkKCBhYWJiQm91bmRzICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHRhYWJiQm91bmRzLm1pbiA9IG1pbi55O1xuXHRcdGFhYmJCb3VuZHMubWF4ID0gbWF4Lnk7XG5cdFx0aWYgKCBhbGlnbmVkU2F0Qm91bmRzWyAxIF0uaXNTZXBhcmF0ZWQoIGFhYmJCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdGFhYmJCb3VuZHMubWluID0gbWluLno7XG5cdFx0YWFiYkJvdW5kcy5tYXggPSBtYXguejtcblx0XHRpZiAoIGFsaWduZWRTYXRCb3VuZHNbIDIgXS5pc1NlcGFyYXRlZCggYWFiYkJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgYXhpcyA9IHNhdEF4ZXNbIGkgXTtcblx0XHRcdGNvbnN0IHNiID0gc2F0Qm91bmRzWyBpIF07XG5cdFx0XHRhYWJiQm91bmRzLnNldEZyb21Cb3goIGF4aXMsIGJveCApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggYWFiYkJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRydWU7XG5cblx0fTtcblxufSApKCk7XG5cbi8qKlxuICogUmV0dXJucyB0cnVlIGlmIGludGVyc2VjdGluZyB3aXRoIHRoZSBwcm92aWRlZCB0cmlhbmdsZS5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtUcmlhbmdsZX0gdHJpYW5nbGVcbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5PcmllbnRlZEJveC5wcm90b3R5cGUuaW50ZXJzZWN0c1RyaWFuZ2xlID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3Qgc2FUcmkgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcblx0Y29uc3QgcG9pbnRzQXJyID0gLyogQF9fUFVSRV9fICovIG5ldyBBcnJheSggMyApO1xuXHRjb25zdCBjYWNoZWRTYXRCb3VuZHMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdGNvbnN0IGNhY2hlZFNhdEJvdW5kczIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCk7XG5cdGNvbnN0IGNhY2hlZEF4aXMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0cmV0dXJuIGZ1bmN0aW9uIGludGVyc2VjdHNUcmlhbmdsZSggdHJpYW5nbGUgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRpZiAoICEgdHJpYW5nbGUuaXNFeHRlbmRlZFRyaWFuZ2xlICkge1xuXG5cdFx0XHRzYVRyaS5jb3B5KCB0cmlhbmdsZSApO1xuXHRcdFx0c2FUcmkudXBkYXRlKCk7XG5cdFx0XHR0cmlhbmdsZSA9IHNhVHJpO1xuXG5cdFx0fSBlbHNlIGlmICggdHJpYW5nbGUubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRyaWFuZ2xlLnVwZGF0ZSgpO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlcyA9IHRoaXMuc2F0QXhlcztcblxuXHRcdHBvaW50c0FyclsgMCBdID0gdHJpYW5nbGUuYTtcblx0XHRwb2ludHNBcnJbIDEgXSA9IHRyaWFuZ2xlLmI7XG5cdFx0cG9pbnRzQXJyWyAyIF0gPSB0cmlhbmdsZS5jO1xuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHNbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlc1sgaSBdO1xuXHRcdFx0Y2FjaGVkU2F0Qm91bmRzLnNldEZyb21Qb2ludHMoIHNhLCBwb2ludHNBcnIgKTtcblx0XHRcdGlmICggc2IuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgdHJpU2F0Qm91bmRzID0gdHJpYW5nbGUuc2F0Qm91bmRzO1xuXHRcdGNvbnN0IHRyaVNhdEF4ZXMgPSB0cmlhbmdsZS5zYXRBeGVzO1xuXHRcdGNvbnN0IHBvaW50cyA9IHRoaXMucG9pbnRzO1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHNiID0gdHJpU2F0Qm91bmRzWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHRyaVNhdEF4ZXNbIGkgXTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgcG9pbnRzICk7XG5cdFx0XHRpZiAoIHNiLmlzU2VwYXJhdGVkKCBjYWNoZWRTYXRCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHRcdC8vIGNoZWNrIGNyb3NzZWQgYXhlc1xuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IDM7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IHNhMSA9IHNhdEF4ZXNbIGkgXTtcblx0XHRcdGZvciAoIGxldCBpMiA9IDA7IGkyIDwgNDsgaTIgKysgKSB7XG5cblx0XHRcdFx0Y29uc3Qgc2EyID0gdHJpU2F0QXhlc1sgaTIgXTtcblx0XHRcdFx0Y2FjaGVkQXhpcy5jcm9zc1ZlY3RvcnMoIHNhMSwgc2EyICk7XG5cdFx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBjYWNoZWRBeGlzLCBwb2ludHNBcnIgKTtcblx0XHRcdFx0Y2FjaGVkU2F0Qm91bmRzMi5zZXRGcm9tUG9pbnRzKCBjYWNoZWRBeGlzLCBwb2ludHMgKTtcblx0XHRcdFx0aWYgKCBjYWNoZWRTYXRCb3VuZHMuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kczIgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIHRydWU7XG5cblx0fTtcblxufSApKCk7XG5cbi8qKlxuICogUmV0dXJucyB0aGUgZGlzdGFuY2UgdG8gdGhlIHByb3ZpZGVkIHBvaW50LiBTZXRzIGB0YXJnZXRgIHRvIHRoZSBjbG9zZXN0IHBvaW50IG9uIHRoZSBzdXJmYWNlXG4gKiBvZiB0aGUgYm94IGlmIHByb3ZpZGVkLlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHBvaW50XG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHRhcmdldFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuT3JpZW50ZWRCb3gucHJvdG90eXBlLmNsb3Nlc3RQb2ludFRvUG9pbnQgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9Qb2ludCggcG9pbnQsIHRhcmdldDEgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHR0YXJnZXQxXG5cdFx0XHQuY29weSggcG9pbnQgKVxuXHRcdFx0LmFwcGx5TWF0cml4NCggdGhpcy5pbnZNYXRyaXggKVxuXHRcdFx0LmNsYW1wKCB0aGlzLm1pbiwgdGhpcy5tYXggKVxuXHRcdFx0LmFwcGx5TWF0cml4NCggdGhpcy5tYXRyaXggKTtcblxuXHRcdHJldHVybiB0YXJnZXQxO1xuXG5cdH07XG5cbn0gKSgpO1xuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBwb2ludC5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludFxuICogQHJldHVybnMge251bWJlcn1cbiAqL1xuT3JpZW50ZWRCb3gucHJvdG90eXBlLmRpc3RhbmNlVG9Qb2ludCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHRhcmdldCA9IG5ldyBWZWN0b3IzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBkaXN0YW5jZVRvUG9pbnQoIHBvaW50ICkge1xuXG5cdFx0dGhpcy5jbG9zZXN0UG9pbnRUb1BvaW50KCBwb2ludCwgdGFyZ2V0ICk7XG5cdFx0cmV0dXJuIHBvaW50LmRpc3RhbmNlVG8oIHRhcmdldCApO1xuXG5cdH07XG5cbn0gKSgpO1xuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBib3guIGB0aHJlc2hvbGRgIGlzIGFuIG9wdGlvbmFsIGRpc3RhbmNlIHRvIHJldHVybiBlYXJseVxuICogaWYgdGhlIGRpc3RhbmNlIGlzIGZvdW5kIHRvIGJlIHdpdGhpbiBpdC4gYHRhcmdldDFgIGFuZCBgdGFyZ2V0MmAgYXJlIHNldCB0byB0aGUgcG9pbnRzIG9uIHRoZVxuICogc3VyZmFjZSBvZiB0aGlzIGJveCBhbmQgdGhlIGBib3hgIGFyZ3VtZW50IHJlc3BlY3RpdmVseS5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtCb3gzfSBib3hcbiAqIEBwYXJhbSB7bnVtYmVyfSBbdGhyZXNob2xkPTBdXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbk9yaWVudGVkQm94LnByb3RvdHlwZS5kaXN0YW5jZVRvQm94ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3QgeHl6RmllbGRzID0gWyAneCcsICd5JywgJ3onIF07XG5cdGNvbnN0IHNlZ21lbnRzMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgQXJyYXkoIDEyICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IExpbmUzKCkgKTtcblx0Y29uc3Qgc2VnbWVudHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBBcnJheSggMTIgKS5maWxsKCkubWFwKCAoKSA9PiBuZXcgTGluZTMoKSApO1xuXG5cdGNvbnN0IHBvaW50MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBwb2ludDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuXHQvLyBlYXJseSBvdXQgaWYgd2UgZmluZCBhIHZhbHVlIGJlbG93IHRocmVzaG9sZFxuXHRyZXR1cm4gZnVuY3Rpb24gZGlzdGFuY2VUb0JveCggYm94LCB0aHJlc2hvbGQgPSAwLCB0YXJnZXQxID0gbnVsbCwgdGFyZ2V0MiA9IG51bGwgKSB7XG5cblx0XHRpZiAoIHRoaXMubmVlZHNVcGRhdGUgKSB7XG5cblx0XHRcdHRoaXMudXBkYXRlKCk7XG5cblx0XHR9XG5cblx0XHRpZiAoIHRoaXMuaW50ZXJzZWN0c0JveCggYm94ICkgKSB7XG5cblx0XHRcdGlmICggdGFyZ2V0MSB8fCB0YXJnZXQyICkge1xuXG5cdFx0XHRcdGJveC5nZXRDZW50ZXIoIHBvaW50MiApO1xuXHRcdFx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50MiwgcG9pbnQxICk7XG5cdFx0XHRcdGJveC5jbG9zZXN0UG9pbnRUb1BvaW50KCBwb2ludDEsIHBvaW50MiApO1xuXG5cdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggcG9pbnQyICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIDA7XG5cblx0XHR9XG5cblx0XHRjb25zdCB0aHJlc2hvbGQyID0gdGhyZXNob2xkICogdGhyZXNob2xkO1xuXHRcdGNvbnN0IG1pbiA9IGJveC5taW47XG5cdFx0Y29uc3QgbWF4ID0gYm94Lm1heDtcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblxuXG5cdFx0Ly8gaXRlcmF0ZSBvdmVyIGV2ZXJ5IGVkZ2UgYW5kIGNvbXBhcmUgZGlzdGFuY2VzXG5cdFx0bGV0IGNsb3Nlc3REaXN0YW5jZVNxID0gSW5maW5pdHk7XG5cblx0XHQvLyBjaGVjayBvdmVyIGFsbCB0aGVzZSBwb2ludHNcblx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCA4OyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBwID0gcG9pbnRzWyBpIF07XG5cdFx0XHRwb2ludDIuY29weSggcCApLmNsYW1wKCBtaW4sIG1heCApO1xuXG5cdFx0XHRjb25zdCBkaXN0ID0gcC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRpZiAoIGRpc3QgPCBjbG9zZXN0RGlzdGFuY2VTcSApIHtcblxuXHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3Q7XG5cdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcCApO1xuXHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdGlmICggZGlzdCA8IHRocmVzaG9sZDIgKSByZXR1cm4gTWF0aC5zcXJ0KCBkaXN0ICk7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdC8vIGdlbmVyYXRlIGFuZCBjaGVjayBhbGwgbGluZSBzZWdtZW50IGRpc3RhbmNlc1xuXHRcdGxldCBjb3VudCA9IDA7XG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Zm9yICggbGV0IGkxID0gMDsgaTEgPD0gMTsgaTEgKysgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkyID0gMDsgaTIgPD0gMTsgaTIgKysgKSB7XG5cblx0XHRcdFx0XHRjb25zdCBuZXh0SW5kZXggPSAoIGkgKyAxICkgJSAzO1xuXHRcdFx0XHRcdGNvbnN0IG5leHRJbmRleDIgPSAoIGkgKyAyICkgJSAzO1xuXG5cdFx0XHRcdFx0Ly8gZ2V0IG9iYiBsaW5lIHNlZ21lbnRzXG5cdFx0XHRcdFx0Y29uc3QgaW5kZXggPSBpMSA8PCBuZXh0SW5kZXggfCBpMiA8PCBuZXh0SW5kZXgyO1xuXHRcdFx0XHRcdGNvbnN0IGluZGV4MiA9IDEgPDwgaSB8IGkxIDw8IG5leHRJbmRleCB8IGkyIDw8IG5leHRJbmRleDI7XG5cdFx0XHRcdFx0Y29uc3QgcDEgPSBwb2ludHNbIGluZGV4IF07XG5cdFx0XHRcdFx0Y29uc3QgcDIgPSBwb2ludHNbIGluZGV4MiBdO1xuXHRcdFx0XHRcdGNvbnN0IGxpbmUxID0gc2VnbWVudHMxWyBjb3VudCBdO1xuXHRcdFx0XHRcdGxpbmUxLnNldCggcDEsIHAyICk7XG5cblxuXHRcdFx0XHRcdC8vIGdldCBhYWJiIGxpbmUgc2VnbWVudHNcblx0XHRcdFx0XHRjb25zdCBmMSA9IHh5ekZpZWxkc1sgaSBdO1xuXHRcdFx0XHRcdGNvbnN0IGYyID0geHl6RmllbGRzWyBuZXh0SW5kZXggXTtcblx0XHRcdFx0XHRjb25zdCBmMyA9IHh5ekZpZWxkc1sgbmV4dEluZGV4MiBdO1xuXHRcdFx0XHRcdGNvbnN0IGxpbmUyID0gc2VnbWVudHMyWyBjb3VudCBdO1xuXHRcdFx0XHRcdGNvbnN0IHN0YXJ0ID0gbGluZTIuc3RhcnQ7XG5cdFx0XHRcdFx0Y29uc3QgZW5kID0gbGluZTIuZW5kO1xuXG5cdFx0XHRcdFx0c3RhcnRbIGYxIF0gPSBtaW5bIGYxIF07XG5cdFx0XHRcdFx0c3RhcnRbIGYyIF0gPSBpMSA/IG1pblsgZjIgXSA6IG1heFsgZjIgXTtcblx0XHRcdFx0XHRzdGFydFsgZjMgXSA9IGkyID8gbWluWyBmMyBdIDogbWF4WyBmMyBdO1xuXG5cdFx0XHRcdFx0ZW5kWyBmMSBdID0gbWF4WyBmMSBdO1xuXHRcdFx0XHRcdGVuZFsgZjIgXSA9IGkxID8gbWluWyBmMiBdIDogbWF4WyBmMiBdO1xuXHRcdFx0XHRcdGVuZFsgZjMgXSA9IGkyID8gbWluWyBmMyBdIDogbWF4WyBmMyBdO1xuXG5cdFx0XHRcdFx0Y291bnQgKys7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBjaGVjayBhbGwgdGhlIG90aGVyIGJveGVzIHBvaW50XG5cdFx0Zm9yICggbGV0IHggPSAwOyB4IDw9IDE7IHggKysgKSB7XG5cblx0XHRcdGZvciAoIGxldCB5ID0gMDsgeSA8PSAxOyB5ICsrICkge1xuXG5cdFx0XHRcdGZvciAoIGxldCB6ID0gMDsgeiA8PSAxOyB6ICsrICkge1xuXG5cdFx0XHRcdFx0cG9pbnQyLnggPSB4ID8gbWF4LnggOiBtaW4ueDtcblx0XHRcdFx0XHRwb2ludDIueSA9IHkgPyBtYXgueSA6IG1pbi55O1xuXHRcdFx0XHRcdHBvaW50Mi56ID0geiA/IG1heC56IDogbWluLno7XG5cblx0XHRcdFx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50MiwgcG9pbnQxICk7XG5cdFx0XHRcdFx0Y29uc3QgZGlzdCA9IHBvaW50Mi5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQxICk7XG5cdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVNxID0gZGlzdDtcblx0XHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdFx0XHRpZiAoIGRpc3QgPCB0aHJlc2hvbGQyICkgcmV0dXJuIE1hdGguc3FydCggZGlzdCApO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMTI7IGkgKysgKSB7XG5cblx0XHRcdGNvbnN0IGwxID0gc2VnbWVudHMxWyBpIF07XG5cdFx0XHRmb3IgKCBsZXQgaTIgPSAwOyBpMiA8IDEyOyBpMiArKyApIHtcblxuXHRcdFx0XHRjb25zdCBsMiA9IHNlZ21lbnRzMlsgaTIgXTtcblx0XHRcdFx0Y2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGwxLCBsMiwgcG9pbnQxLCBwb2ludDIgKTtcblx0XHRcdFx0Y29uc3QgZGlzdCA9IHBvaW50MS5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDIgKTtcblxuXHRcdFx0XHRcdGlmICggZGlzdCA8IHRocmVzaG9sZDIgKSByZXR1cm4gTWF0aC5zcXJ0KCBkaXN0ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gTWF0aC5zcXJ0KCBjbG9zZXN0RGlzdGFuY2VTcSApO1xuXG5cdH07XG5cbn0gKSgpO1xuIiwgImltcG9ydCB7IFZlY3RvcjMgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBjbGFzcyBTZXBhcmF0aW5nQXhpc0JvdW5kcyB7XG5cblx0Y29uc3RydWN0b3IoKSB7XG5cblx0XHR0aGlzLm1pbiA9IEluZmluaXR5O1xuXHRcdHRoaXMubWF4ID0gLSBJbmZpbml0eTtcblxuXHR9XG5cblx0c2V0RnJvbVBvaW50c0ZpZWxkKCBwb2ludHMsIGZpZWxkICkge1xuXG5cdFx0bGV0IG1pbiA9IEluZmluaXR5O1xuXHRcdGxldCBtYXggPSAtIEluZmluaXR5O1xuXHRcdGZvciAoIGxldCBpID0gMCwgbCA9IHBvaW50cy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBwID0gcG9pbnRzWyBpIF07XG5cdFx0XHRjb25zdCB2YWwgPSBwWyBmaWVsZCBdO1xuXHRcdFx0bWluID0gdmFsIDwgbWluID8gdmFsIDogbWluO1xuXHRcdFx0bWF4ID0gdmFsID4gbWF4ID8gdmFsIDogbWF4O1xuXG5cdFx0fVxuXG5cdFx0dGhpcy5taW4gPSBtaW47XG5cdFx0dGhpcy5tYXggPSBtYXg7XG5cblx0fVxuXG5cdHNldEZyb21Qb2ludHMoIGF4aXMsIHBvaW50cyApIHtcblxuXHRcdGxldCBtaW4gPSBJbmZpbml0eTtcblx0XHRsZXQgbWF4ID0gLSBJbmZpbml0eTtcblx0XHRmb3IgKCBsZXQgaSA9IDAsIGwgPSBwb2ludHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgcCA9IHBvaW50c1sgaSBdO1xuXHRcdFx0Y29uc3QgdmFsID0gYXhpcy5kb3QoIHAgKTtcblx0XHRcdG1pbiA9IHZhbCA8IG1pbiA/IHZhbCA6IG1pbjtcblx0XHRcdG1heCA9IHZhbCA+IG1heCA/IHZhbCA6IG1heDtcblxuXHRcdH1cblxuXHRcdHRoaXMubWluID0gbWluO1xuXHRcdHRoaXMubWF4ID0gbWF4O1xuXG5cdH1cblxuXHRpc1NlcGFyYXRlZCggb3RoZXIgKSB7XG5cblx0XHRyZXR1cm4gdGhpcy5taW4gPiBvdGhlci5tYXggfHwgb3RoZXIubWluID4gdGhpcy5tYXg7XG5cblx0fVxuXG59XG5cblNlcGFyYXRpbmdBeGlzQm91bmRzLnByb3RvdHlwZS5zZXRGcm9tQm94ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Y29uc3QgcCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gc2V0RnJvbUJveCggYXhpcywgYm94ICkge1xuXG5cdFx0Y29uc3QgYm94TWluID0gYm94Lm1pbjtcblx0XHRjb25zdCBib3hNYXggPSBib3gubWF4O1xuXHRcdGxldCBtaW4gPSBJbmZpbml0eTtcblx0XHRsZXQgbWF4ID0gLSBJbmZpbml0eTtcblx0XHRmb3IgKCBsZXQgeCA9IDA7IHggPD0gMTsgeCArKyApIHtcblxuXHRcdFx0Zm9yICggbGV0IHkgPSAwOyB5IDw9IDE7IHkgKysgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IHogPSAwOyB6IDw9IDE7IHogKysgKSB7XG5cblx0XHRcdFx0XHRwLnggPSBib3hNaW4ueCAqIHggKyBib3hNYXgueCAqICggMSAtIHggKTtcblx0XHRcdFx0XHRwLnkgPSBib3hNaW4ueSAqIHkgKyBib3hNYXgueSAqICggMSAtIHkgKTtcblx0XHRcdFx0XHRwLnogPSBib3hNaW4ueiAqIHogKyBib3hNYXgueiAqICggMSAtIHogKTtcblxuXHRcdFx0XHRcdGNvbnN0IHZhbCA9IGF4aXMuZG90KCBwICk7XG5cdFx0XHRcdFx0bWluID0gTWF0aC5taW4oIHZhbCwgbWluICk7XG5cdFx0XHRcdFx0bWF4ID0gTWF0aC5tYXgoIHZhbCwgbWF4ICk7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHR0aGlzLm1pbiA9IG1pbjtcblx0XHR0aGlzLm1heCA9IG1heDtcblxuXHR9O1xuXG59ICkoKTtcblxuZXhwb3J0IGNvbnN0IGFyZUludGVyc2VjdGluZyA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IGNhY2hlU2F0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gYXJlSW50ZXJzZWN0aW5nKCBzaGFwZTEsIHNoYXBlMiApIHtcblxuXHRcdGNvbnN0IHBvaW50czEgPSBzaGFwZTEucG9pbnRzO1xuXHRcdGNvbnN0IHNhdEF4ZXMxID0gc2hhcGUxLnNhdEF4ZXM7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzMSA9IHNoYXBlMS5zYXRCb3VuZHM7XG5cblx0XHRjb25zdCBwb2ludHMyID0gc2hhcGUyLnBvaW50cztcblx0XHRjb25zdCBzYXRBeGVzMiA9IHNoYXBlMi5zYXRBeGVzO1xuXHRcdGNvbnN0IHNhdEJvdW5kczIgPSBzaGFwZTIuc2F0Qm91bmRzO1xuXG5cdFx0Ly8gY2hlY2sgYXhlcyBvZiB0aGUgZmlyc3Qgc2hhcGVcblx0XHRmb3IgKCBsZXQgaSA9IDA7IGkgPCAzOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kczFbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlczFbIGkgXTtcblx0XHRcdGNhY2hlU2F0Qm91bmRzLnNldEZyb21Qb2ludHMoIHNhLCBwb2ludHMyICk7XG5cdFx0XHRpZiAoIHNiLmlzU2VwYXJhdGVkKCBjYWNoZVNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgYXhlcyBvZiB0aGUgc2Vjb25kIHNoYXBlXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHMyWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHNhdEF4ZXMyWyBpIF07XG5cdFx0XHRjYWNoZVNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgcG9pbnRzMSApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggY2FjaGVTYXRCb3VuZHMgKSApIHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHR9O1xuXG59ICkoKTtcbiIsICIvKiogQGltcG9ydCB7IFNwaGVyZSB9IGZyb20gJ3RocmVlJyAqL1xuaW1wb3J0IHsgVHJpYW5nbGUsIFZlY3RvcjMsIFZlY3RvcjIsIExpbmUzLCBQbGFuZSB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IFNlcGFyYXRpbmdBeGlzQm91bmRzIH0gZnJvbSAnLi9TZXBhcmF0aW5nQXhpc0JvdW5kcy5qcyc7XG5pbXBvcnQgeyBjbG9zZXN0UG9pbnRzU2VnbWVudFRvU2VnbWVudCwgc3BoZXJlSW50ZXJzZWN0VHJpYW5nbGUgfSBmcm9tICcuL01hdGhVdGlsaXRpZXMuanMnO1xuXG5jb25zdCBjb21wb25lbnRLZXlzID0gWyAneCcsICd5JywgJ3onIF07XG5jb25zdCBaRVJPX0VQU0lMT04gPSAxZS0xNTtcbmNvbnN0IFpFUk9fRVBTSUxPTl9TUVIgPSBaRVJPX0VQU0lMT04gKiBaRVJPX0VQU0lMT047XG5mdW5jdGlvbiBpc05lYXJaZXJvKCB2YWx1ZSApIHtcblxuXHRyZXR1cm4gTWF0aC5hYnMoIHZhbHVlICkgPCBaRVJPX0VQU0lMT047XG5cbn1cblxuLyoqXG4gKiBBbiBleHRlbmRlZCB2ZXJzaW9uIG9mIHRocmVlLmpzJyBUcmlhbmdsZSBjbGFzcy4gQSB2YXJpZXR5IG9mIGRlcml2YXRpdmUgdmFsdWVzIGFyZSBjYWNoZWQgb25cbiAqIHRoZSBvYmplY3QgdG8gYWNjZWxlcmF0ZSB0aGUgaW50ZXJzZWN0aW9uIGZ1bmN0aW9ucy4gYC5uZWVkc1VwZGF0ZWAgbXVzdCBiZSBzZXQgdG8gdHJ1ZSB3aGVuXG4gKiBtb2RpZnlpbmcgdGhlIHRyaWFuZ2xlIHBhcmFtZXRlcnMuXG4gKiBAZXh0ZW5kcyBUcmlhbmdsZVxuICovXG5leHBvcnQgY2xhc3MgRXh0ZW5kZWRUcmlhbmdsZSBleHRlbmRzIFRyaWFuZ2xlIHtcblxuXHRjb25zdHJ1Y3RvciggLi4uYXJncyApIHtcblxuXHRcdHN1cGVyKCAuLi5hcmdzICk7XG5cblx0XHR0aGlzLmlzRXh0ZW5kZWRUcmlhbmdsZSA9IHRydWU7XG5cdFx0dGhpcy5zYXRBeGVzID0gbmV3IEFycmF5KCA0ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFZlY3RvcjMoKSApO1xuXHRcdHRoaXMuc2F0Qm91bmRzID0gbmV3IEFycmF5KCA0ICkuZmlsbCgpLm1hcCggKCkgPT4gbmV3IFNlcGFyYXRpbmdBeGlzQm91bmRzKCkgKTtcblx0XHR0aGlzLnBvaW50cyA9IFsgdGhpcy5hLCB0aGlzLmIsIHRoaXMuYyBdO1xuXHRcdHRoaXMucGxhbmUgPSBuZXcgUGxhbmUoKTtcblx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ID0gZmFsc2U7XG5cdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgPSBmYWxzZTtcblx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50ID0gbmV3IExpbmUzKCk7XG5cblx0XHQvKipcblx0XHQgKiBJbmRpY2F0ZXMgdGhhdCB0aGUgdHJpYW5nbGUgZmllbGRzIGhhdmUgY2hhbmdlZCBzbyBjYWNoZWQgdmFyaWFibGVzIHRvIGFjY2VsZXJhdGUgb3RoZXJcblx0XHQgKiBmdW5jdGlvbiBleGVjdXRpb24gY2FuIGJlIHVwZGF0ZWQuIE11c3QgYmUgc2V0IHRvIHRydWUgYWZ0ZXIgbW9kaWZ5aW5nIHRoZSB0cmlhbmdsZVxuXHRcdCAqIGBhYCwgYGJgLCBgY2AgZmllbGRzLlxuXHRcdCAqIEB0eXBlIHtib29sZWFufVxuXHRcdCAqL1xuXHRcdHRoaXMubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdH1cblxuXHQvKipcblx0ICogUmV0dXJucyB3aGV0aGVyIHRoZSB0cmlhbmdsZSBpbnRlcnNlY3RzIHRoZSBnaXZlbiBzcGhlcmUuXG5cdCAqIEBwYXJhbSB7U3BoZXJlfSBzcGhlcmVcblx0ICogQHJldHVybnMge2Jvb2xlYW59XG5cdCAqL1xuXHRpbnRlcnNlY3RzU3BoZXJlKCBzcGhlcmUgKSB7XG5cblx0XHRyZXR1cm4gc3BoZXJlSW50ZXJzZWN0VHJpYW5nbGUoIHNwaGVyZSwgdGhpcyApO1xuXG5cdH1cblxuXHR1cGRhdGUoKSB7XG5cblx0XHRjb25zdCBhID0gdGhpcy5hO1xuXHRcdGNvbnN0IGIgPSB0aGlzLmI7XG5cdFx0Y29uc3QgYyA9IHRoaXMuYztcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblxuXHRcdGNvbnN0IHNhdEF4ZXMgPSB0aGlzLnNhdEF4ZXM7XG5cdFx0Y29uc3Qgc2F0Qm91bmRzID0gdGhpcy5zYXRCb3VuZHM7XG5cblx0XHRjb25zdCBheGlzMCA9IHNhdEF4ZXNbIDAgXTtcblx0XHRjb25zdCBzYWIwID0gc2F0Qm91bmRzWyAwIF07XG5cdFx0dGhpcy5nZXROb3JtYWwoIGF4aXMwICk7XG5cdFx0c2FiMC5zZXRGcm9tUG9pbnRzKCBheGlzMCwgcG9pbnRzICk7XG5cblx0XHRjb25zdCBheGlzMSA9IHNhdEF4ZXNbIDEgXTtcblx0XHRjb25zdCBzYWIxID0gc2F0Qm91bmRzWyAxIF07XG5cdFx0YXhpczEuc3ViVmVjdG9ycyggYSwgYiApO1xuXHRcdHNhYjEuc2V0RnJvbVBvaW50cyggYXhpczEsIHBvaW50cyApO1xuXG5cdFx0Y29uc3QgYXhpczIgPSBzYXRBeGVzWyAyIF07XG5cdFx0Y29uc3Qgc2FiMiA9IHNhdEJvdW5kc1sgMiBdO1xuXHRcdGF4aXMyLnN1YlZlY3RvcnMoIGIsIGMgKTtcblx0XHRzYWIyLnNldEZyb21Qb2ludHMoIGF4aXMyLCBwb2ludHMgKTtcblxuXHRcdGNvbnN0IGF4aXMzID0gc2F0QXhlc1sgMyBdO1xuXHRcdGNvbnN0IHNhYjMgPSBzYXRCb3VuZHNbIDMgXTtcblx0XHRheGlzMy5zdWJWZWN0b3JzKCBjLCBhICk7XG5cdFx0c2FiMy5zZXRGcm9tUG9pbnRzKCBheGlzMywgcG9pbnRzICk7XG5cblx0XHRjb25zdCBsZW5ndGhBQiA9IGF4aXMxLmxlbmd0aCgpO1xuXHRcdGNvbnN0IGxlbmd0aEJDID0gYXhpczIubGVuZ3RoKCk7XG5cdFx0Y29uc3QgbGVuZ3RoQ0EgPSBheGlzMy5sZW5ndGgoKTtcblxuXHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1BvaW50ID0gZmFsc2U7XG5cdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCA9IGZhbHNlO1xuXG5cdFx0aWYgKCBsZW5ndGhBQiA8IFpFUk9fRVBTSUxPTiApIHtcblxuXHRcdFx0aWYgKCBsZW5ndGhCQyA8IFpFUk9fRVBTSUxPTiB8fCBsZW5ndGhDQSA8IFpFUk9fRVBTSUxPTiApIHtcblxuXHRcdFx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9Qb2ludCA9IHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0dGhpcy5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCA9IHRydWU7XG5cdFx0XHRcdHRoaXMuZGVnZW5lcmF0ZVNlZ21lbnQuc3RhcnQuY29weSggYSApO1xuXHRcdFx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50LmVuZC5jb3B5KCBjICk7XG5cblx0XHRcdH1cblxuXHRcdH0gZWxzZSBpZiAoIGxlbmd0aEJDIDwgWkVST19FUFNJTE9OICkge1xuXG5cdFx0XHRpZiAoIGxlbmd0aENBIDwgWkVST19FUFNJTE9OICkge1xuXG5cdFx0XHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1BvaW50ID0gdHJ1ZTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0aGlzLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ID0gdHJ1ZTtcblx0XHRcdFx0dGhpcy5kZWdlbmVyYXRlU2VnbWVudC5zdGFydC5jb3B5KCBiICk7XG5cdFx0XHRcdHRoaXMuZGVnZW5lcmF0ZVNlZ21lbnQuZW5kLmNvcHkoIGEgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIGlmICggbGVuZ3RoQ0EgPCBaRVJPX0VQU0lMT04gKSB7XG5cblx0XHRcdHRoaXMuaXNEZWdlbmVyYXRlSW50b1NlZ21lbnQgPSB0cnVlO1xuXHRcdFx0dGhpcy5kZWdlbmVyYXRlU2VnbWVudC5zdGFydC5jb3B5KCBjICk7XG5cdFx0XHR0aGlzLmRlZ2VuZXJhdGVTZWdtZW50LmVuZC5jb3B5KCBiICk7XG5cblx0XHR9XG5cblx0XHR0aGlzLnBsYW5lLnNldEZyb21Ob3JtYWxBbmRDb3BsYW5hclBvaW50KCBheGlzMCwgYSApO1xuXG5cdFx0dGhpcy5uZWVkc1VwZGF0ZSA9IGZhbHNlO1xuXG5cdH1cblxufVxuXG4vKipcbiAqIFJldHVybnMgdGhlIGRpc3RhbmNlIHRvIHRoZSBwcm92aWRlZCBsaW5lIHNlZ21lbnQuIGB0YXJnZXQxYCBhbmQgYHRhcmdldDJgIGFyZSBzZXQgdG8gdGhlXG4gKiBjbG9zZXN0IHBvaW50cyBvbiB0aGUgdHJpYW5nbGUgYW5kIHNlZ21lbnQgcmVzcGVjdGl2ZWx5LlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge0xpbmUzfSBzZWdtZW50XG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbkV4dGVuZGVkVHJpYW5nbGUucHJvdG90eXBlLmNsb3Nlc3RQb2ludFRvU2VnbWVudCA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHBvaW50MSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBwb2ludDIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZWRnZSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTGluZTMoKTtcblxuXHRyZXR1cm4gZnVuY3Rpb24gZGlzdGFuY2VUb1NlZ21lbnQoIHNlZ21lbnQsIHRhcmdldDEgPSBudWxsLCB0YXJnZXQyID0gbnVsbCApIHtcblxuXHRcdGlmICggdGhpcy5uZWVkc1VwZGF0ZSApIHtcblxuXHRcdFx0dGhpcy51cGRhdGUoKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHsgc3RhcnQsIGVuZCB9ID0gc2VnbWVudDtcblx0XHRjb25zdCBwb2ludHMgPSB0aGlzLnBvaW50cztcblx0XHRsZXQgZGlzdFNxO1xuXHRcdGxldCBjbG9zZXN0RGlzdGFuY2VTcSA9IEluZmluaXR5O1xuXG5cdFx0Y29uc3Qgc3RhcnREaXN0ID0gdGhpcy5wbGFuZS5kaXN0YW5jZVRvUG9pbnQoIHN0YXJ0ICk7XG5cdFx0Y29uc3QgZW5kRGlzdCA9IHRoaXMucGxhbmUuZGlzdGFuY2VUb1BvaW50KCBlbmQgKTtcblx0XHRpZiAoXG5cdFx0XHRzdGFydERpc3QgKiBlbmREaXN0IDwgMCAmJlxuXHRcdFx0dGhpcy5wbGFuZS5pbnRlcnNlY3RMaW5lKCBzZWdtZW50LCBwb2ludDEgKSAhPT0gbnVsbCAmJlxuXHRcdFx0dGhpcy5jb250YWluc1BvaW50KCBwb2ludDEgKVxuXHRcdCkge1xuXG5cdFx0XHRpZiAoIHRhcmdldDEgKSB0YXJnZXQxLmNvcHkoIHBvaW50MSApO1xuXHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDEgKTtcblx0XHRcdHJldHVybiAwO1xuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgdGhlIHRyaWFuZ2xlIGVkZ2VzXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgbmV4dGkgPSAoIGkgKyAxICkgJSAzO1xuXHRcdFx0ZWRnZS5zdGFydC5jb3B5KCBwb2ludHNbIGkgXSApO1xuXHRcdFx0ZWRnZS5lbmQuY29weSggcG9pbnRzWyBuZXh0aSBdICk7XG5cblx0XHRcdGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50KCBlZGdlLCBzZWdtZW50LCBwb2ludDEsIHBvaW50MiApO1xuXG5cdFx0XHRkaXN0U3EgPSBwb2ludDEuZGlzdGFuY2VUb1NxdWFyZWQoIHBvaW50MiApO1xuXHRcdFx0aWYgKCBkaXN0U3EgPCBjbG9zZXN0RGlzdGFuY2VTcSApIHtcblxuXHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdFx0aWYgKCB0YXJnZXQxICkgdGFyZ2V0MS5jb3B5KCBwb2ludDEgKTtcblx0XHRcdFx0aWYgKCB0YXJnZXQyICkgdGFyZ2V0Mi5jb3B5KCBwb2ludDIgKTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gY2hlY2sgZW5kIHBvaW50c1xuXHRcdHRoaXMuY2xvc2VzdFBvaW50VG9Qb2ludCggc3RhcnQsIHBvaW50MSApO1xuXHRcdGRpc3RTcSA9IHN0YXJ0LmRpc3RhbmNlVG9TcXVhcmVkKCBwb2ludDEgKTtcblx0XHRpZiAoIGRpc3RTcSA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHN0YXJ0ICk7XG5cblx0XHR9XG5cblx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIGVuZCwgcG9pbnQxICk7XG5cdFx0ZGlzdFNxID0gZW5kLmRpc3RhbmNlVG9TcXVhcmVkKCBwb2ludDEgKTtcblx0XHRpZiAoIGRpc3RTcSA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRjbG9zZXN0RGlzdGFuY2VTcSA9IGRpc3RTcTtcblx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQxICk7XG5cdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIGVuZCApO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIE1hdGguc3FydCggY2xvc2VzdERpc3RhbmNlU3EgKTtcblxuXHR9O1xuXG59ICkoKTtcblxuLyoqXG4gKiBSZXR1cm5zIHdoZXRoZXIgdGhlIHRyaWFuZ2xlcyBpbnRlcnNlY3QuIGB0YXJnZXRgIGlzIHNldCB0byB0aGUgbGluZSBzZWdtZW50IHJlcHJlc2VudGluZ1xuICogdGhlIGludGVyc2VjdGlvbi5cbiAqIEBmdW5jdGlvblxuICogQHBhcmFtIHtUcmlhbmdsZX0gb3RoZXJcbiAqIEBwYXJhbSB7TGluZTN9IFt0YXJnZXRdXG4gKiBAcGFyYW0ge2Jvb2xlYW59IFtzdXBwcmVzc0xvZz1mYWxzZV1cbiAqIEByZXR1cm5zIHtib29sZWFufVxuICovXG5FeHRlbmRlZFRyaWFuZ2xlLnByb3RvdHlwZS5pbnRlcnNlY3RzVHJpYW5nbGUgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRjb25zdCBzYVRyaTIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcblx0Y29uc3QgY2FjaGVkU2F0Qm91bmRzID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRjb25zdCBjYWNoZWRTYXRCb3VuZHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBTZXBhcmF0aW5nQXhpc0JvdW5kcygpO1xuXHRjb25zdCB0bXBWZWMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZGlyMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBkaXIyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHRlbXBEaXIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgZWRnZTEgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdGNvbnN0IGVkZ2UyID0gLyogQF9fUFVSRV9fICovIG5ldyBMaW5lMygpO1xuXHRjb25zdCB0ZW1wUG9pbnQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgYm91bmRzMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMigpO1xuXHRjb25zdCBib3VuZHMyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cblx0ZnVuY3Rpb24gY29wbGFuYXJJbnRlcnNlY3RzVHJpYW5nbGUoIHNlbGYsIG90aGVyLCB0YXJnZXQsIHN1cHByZXNzTG9nICkge1xuXG5cdFx0Ly8gUGVyZm9ybSBzZXBhcmF0aW5nIGF4aXMgaW50ZXJzZWN0aW9uIHRlc3Qgb25seSBmb3IgY29wbGFuYXIgdHJpYW5nbGVzXG5cdFx0Ly8gVGhlcmUgc2hvdWxkIGJlIGF0IGxlYXN0IG9uZSBub24tZGVnZW5lcmF0ZSB0cmlhbmdsZSB3aGVuIGNhbGxpbmcgdGhpc1xuXHRcdC8vIE90aGVyd2lzZSB3ZSB3b24ndCBrbm93IHRoZSBwbGFuZSBub3JtYWxcblx0XHRjb25zdCBwbGFuZU5vcm1hbCA9IHRtcFZlYztcblx0XHRpZiAoICEgc2VsZi5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgJiYgISBzZWxmLmlzRGVnZW5lcmF0ZUludG9TZWdtZW50ICkge1xuXG5cdFx0XHRwbGFuZU5vcm1hbC5jb3B5KCBzZWxmLnBsYW5lLm5vcm1hbCApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cGxhbmVOb3JtYWwuY29weSggb3RoZXIucGxhbmUubm9ybWFsICk7XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMxID0gc2VsZi5zYXRCb3VuZHM7XG5cdFx0Y29uc3Qgc2F0QXhlczEgPSBzZWxmLnNhdEF4ZXM7XG5cdFx0Zm9yICggbGV0IGkgPSAxOyBpIDwgNDsgaSArKyApIHtcblxuXHRcdFx0Y29uc3Qgc2IgPSBzYXRCb3VuZHMxWyBpIF07XG5cdFx0XHRjb25zdCBzYSA9IHNhdEF4ZXMxWyBpIF07XG5cdFx0XHRjYWNoZWRTYXRCb3VuZHMuc2V0RnJvbVBvaW50cyggc2EsIG90aGVyLnBvaW50cyApO1xuXHRcdFx0aWYgKCBzYi5pc1NlcGFyYXRlZCggY2FjaGVkU2F0Qm91bmRzICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHRcdHRlbXBEaXIuY29weSggcGxhbmVOb3JtYWwgKS5jcm9zcyggc2EgKTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCB0ZW1wRGlyLCBzZWxmLnBvaW50cyApO1xuXHRcdFx0Y2FjaGVkU2F0Qm91bmRzMi5zZXRGcm9tUG9pbnRzKCB0ZW1wRGlyLCBvdGhlci5wb2ludHMgKTtcblx0XHRcdGlmICggY2FjaGVkU2F0Qm91bmRzLmlzU2VwYXJhdGVkKCBjYWNoZWRTYXRCb3VuZHMyICkgKSByZXR1cm4gZmFsc2U7XG5cblx0XHR9XG5cblx0XHRjb25zdCBzYXRCb3VuZHMyID0gb3RoZXIuc2F0Qm91bmRzO1xuXHRcdGNvbnN0IHNhdEF4ZXMyID0gb3RoZXIuc2F0QXhlcztcblx0XHRmb3IgKCBsZXQgaSA9IDE7IGkgPCA0OyBpICsrICkge1xuXG5cdFx0XHRjb25zdCBzYiA9IHNhdEJvdW5kczJbIGkgXTtcblx0XHRcdGNvbnN0IHNhID0gc2F0QXhlczJbIGkgXTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kcy5zZXRGcm9tUG9pbnRzKCBzYSwgc2VsZi5wb2ludHMgKTtcblx0XHRcdGlmICggc2IuaXNTZXBhcmF0ZWQoIGNhY2hlZFNhdEJvdW5kcyApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR0ZW1wRGlyLmNyb3NzVmVjdG9ycyggcGxhbmVOb3JtYWwsIHNhICk7XG5cdFx0XHRjYWNoZWRTYXRCb3VuZHMuc2V0RnJvbVBvaW50cyggdGVtcERpciwgc2VsZi5wb2ludHMgKTtcblx0XHRcdGNhY2hlZFNhdEJvdW5kczIuc2V0RnJvbVBvaW50cyggdGVtcERpciwgb3RoZXIucG9pbnRzICk7XG5cdFx0XHRpZiAoIGNhY2hlZFNhdEJvdW5kcy5pc1NlcGFyYXRlZCggY2FjaGVkU2F0Qm91bmRzMiApICkgcmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdC8vIFRPRE8gZmluZCB0d28gcG9pbnRzIHRoYXQgaW50ZXJzZWN0IG9uIHRoZSBlZGdlcyBhbmQgbWFrZSB0aGF0IHRoZSByZXN1bHRcblx0XHRcdGlmICggISBzdXBwcmVzc0xvZyApIHtcblxuXHRcdFx0XHRjb25zb2xlLndhcm4oICdFeHRlbmRlZFRyaWFuZ2xlLmludGVyc2VjdHNUcmlhbmdsZTogVHJpYW5nbGVzIGFyZSBjb3BsYW5hciB3aGljaCBkb2VzIG5vdCBzdXBwb3J0IGFuIG91dHB1dCBlZGdlLiBTZXR0aW5nIGVkZ2UgdG8gMCwgMCwgMC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0dGFyZ2V0LnN0YXJ0LnNldCggMCwgMCwgMCApO1xuXHRcdFx0dGFyZ2V0LmVuZC5zZXQoIDAsIDAsIDAgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiB0cnVlO1xuXG5cdH1cblxuXHRmdW5jdGlvbiBmaW5kU2luZ2xlQm91bmRzKCBhLCBiLCBjLCBhUHJvaiwgYlByb2osIGNQcm9qLCBhRGlzdCwgYkRpc3QsIGNEaXN0LCBib3VuZHMsIGVkZ2UgKSB7XG5cblx0XHRsZXQgdCA9IGFEaXN0IC8gKCBhRGlzdCAtIGJEaXN0ICk7XG5cdFx0Ym91bmRzLnggPSBhUHJvaiArICggYlByb2ogLSBhUHJvaiApICogdDtcblx0XHRlZGdlLnN0YXJ0LnN1YlZlY3RvcnMoIGIsIGEgKS5tdWx0aXBseVNjYWxhciggdCApLmFkZCggYSApO1xuXG5cdFx0dCA9IGFEaXN0IC8gKCBhRGlzdCAtIGNEaXN0ICk7XG5cdFx0Ym91bmRzLnkgPSBhUHJvaiArICggY1Byb2ogLSBhUHJvaiApICogdDtcblx0XHRlZGdlLmVuZC5zdWJWZWN0b3JzKCBjLCBhICkubXVsdGlwbHlTY2FsYXIoIHQgKS5hZGQoIGEgKTtcblxuXHR9XG5cblx0LyoqXG5cdCAqIENhbGN1bGF0ZXMgaW50ZXJzZWN0aW9uIHNlZ21lbnQgb2YgYSB0cmlhbmdsZSB3aXRoIGludGVyc2VjdGlvbiBsaW5lLlxuXHQgKiBJbnRlcnNlY3Rpb24gbGluZSBpcyBzbmFwcGVkIHRvIGl0cyBiaWdnZXN0IGNvbXBvbmVudC5cblx0ICogQW5kIHRyaWFuZ2xlIHBvaW50cyBhcmUgcGFzc2VkIGFzIGEgcHJvamVjdGlvbiBvbiB0aGF0IGNvbXBvbmVudC5cblx0ICogQHJldHVybnMge2Jvb2xlYW59IHdoZXRoZXIgdGhpcyBpcyBhIGNvcGxhbmFyIGNhc2Ugb3Igbm90XG5cdCAqL1xuXHRmdW5jdGlvbiBmaW5kSW50ZXJzZWN0aW9uTGluZUJvdW5kcyggc2VsZiwgYVByb2osIGJQcm9qLCBjUHJvaiwgYWJEaXN0LCBhY0Rpc3QsIGFEaXN0LCBiRGlzdCwgY0Rpc3QsIGJvdW5kcywgZWRnZSApIHtcblxuXHRcdGlmICggYWJEaXN0ID4gMCApIHtcblxuXHRcdFx0Ly8gdGhlbiBiY0Rpc3QgPCAwXG5cdFx0XHRmaW5kU2luZ2xlQm91bmRzKCBzZWxmLmMsIHNlbGYuYSwgc2VsZi5iLCBjUHJvaiwgYVByb2osIGJQcm9qLCBjRGlzdCwgYURpc3QsIGJEaXN0LCBib3VuZHMsIGVkZ2UgKTtcblxuXHRcdH0gZWxzZSBpZiAoIGFjRGlzdCA+IDAgKSB7XG5cblx0XHRcdGZpbmRTaW5nbGVCb3VuZHMoIHNlbGYuYiwgc2VsZi5hLCBzZWxmLmMsIGJQcm9qLCBhUHJvaiwgY1Byb2osIGJEaXN0LCBhRGlzdCwgY0Rpc3QsIGJvdW5kcywgZWRnZSApO1xuXG5cdFx0fSBlbHNlIGlmICggYkRpc3QgKiBjRGlzdCA+IDAgfHwgYURpc3QgIT0gMCApIHtcblxuXHRcdFx0ZmluZFNpbmdsZUJvdW5kcyggc2VsZi5hLCBzZWxmLmIsIHNlbGYuYywgYVByb2osIGJQcm9qLCBjUHJvaiwgYURpc3QsIGJEaXN0LCBjRGlzdCwgYm91bmRzLCBlZGdlICk7XG5cblx0XHR9IGVsc2UgaWYgKCBiRGlzdCAhPSAwICkge1xuXG5cdFx0XHRmaW5kU2luZ2xlQm91bmRzKCBzZWxmLmIsIHNlbGYuYSwgc2VsZi5jLCBiUHJvaiwgYVByb2osIGNQcm9qLCBiRGlzdCwgYURpc3QsIGNEaXN0LCBib3VuZHMsIGVkZ2UgKTtcblxuXHRcdH0gZWxzZSBpZiAoIGNEaXN0ICE9IDAgKSB7XG5cblx0XHRcdGZpbmRTaW5nbGVCb3VuZHMoIHNlbGYuYywgc2VsZi5hLCBzZWxmLmIsIGNQcm9qLCBhUHJvaiwgYlByb2osIGNEaXN0LCBhRGlzdCwgYkRpc3QsIGJvdW5kcywgZWRnZSApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHR9XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0fVxuXG5cdGZ1bmN0aW9uIGludGVyc2VjdFRyaWFuZ2xlU2VnbWVudCggdHJpYW5nbGUsIGRlZ2VuZXJhdGVUcmlhbmdsZSwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApIHtcblxuXHRcdGNvbnN0IHNlZ21lbnQgPSBkZWdlbmVyYXRlVHJpYW5nbGUuZGVnZW5lcmF0ZVNlZ21lbnQ7XG5cdFx0Y29uc3Qgc3RhcnREaXN0ID0gdHJpYW5nbGUucGxhbmUuZGlzdGFuY2VUb1BvaW50KCBzZWdtZW50LnN0YXJ0ICk7XG5cdFx0Y29uc3QgZW5kRGlzdCA9IHRyaWFuZ2xlLnBsYW5lLmRpc3RhbmNlVG9Qb2ludCggc2VnbWVudC5lbmQgKTtcblx0XHRpZiAoIGlzTmVhclplcm8oIHN0YXJ0RGlzdCApICkge1xuXG5cdFx0XHRpZiAoIGlzTmVhclplcm8oIGVuZERpc3QgKSApIHtcblxuXHRcdFx0XHRyZXR1cm4gY29wbGFuYXJJbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlLCBkZWdlbmVyYXRlVHJpYW5nbGUsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHQvLyBJcyB0aGlzIGZpbmUgdG8gbW9kaWZ5IHRhcmdldCBldmVuIGlmIHRoZXJlIG1pZ2h0IGJlIG5vIGludGVyc2VjdGlvbj9cblx0XHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggc2VnbWVudC5zdGFydCApO1xuXHRcdFx0XHRcdHRhcmdldC5lbmQuY29weSggc2VnbWVudC5zdGFydCApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRyZXR1cm4gdHJpYW5nbGUuY29udGFpbnNQb2ludCggc2VnbWVudC5zdGFydCApO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2UgaWYgKCBpc05lYXJaZXJvKCBlbmREaXN0ICkgKSB7XG5cblx0XHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRcdHRhcmdldC5zdGFydC5jb3B5KCBzZWdtZW50LmVuZCApO1xuXHRcdFx0XHR0YXJnZXQuZW5kLmNvcHkoIHNlZ21lbnQuZW5kICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmV0dXJuIHRyaWFuZ2xlLmNvbnRhaW5zUG9pbnQoIHNlZ21lbnQuZW5kICk7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRpZiAoIHRyaWFuZ2xlLnBsYW5lLmludGVyc2VjdExpbmUoIHNlZ21lbnQsIHRtcFZlYyApICE9IG51bGwgKSB7XG5cblx0XHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggdG1wVmVjICk7XG5cdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCB0bXBWZWMgKTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0cmV0dXJuIHRyaWFuZ2xlLmNvbnRhaW5zUG9pbnQoIHRtcFZlYyApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH1cblxuXHRmdW5jdGlvbiBpbnRlcnNlY3RUcmlhbmdsZVBvaW50KCB0cmlhbmdsZSwgZGVnZW5lcmF0ZVRyaWFuZ2xlLCB0YXJnZXQgKSB7XG5cblx0XHRjb25zdCBwb2ludCA9IGRlZ2VuZXJhdGVUcmlhbmdsZS5hO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCB0cmlhbmdsZS5wbGFuZS5kaXN0YW5jZVRvUG9pbnQoIHBvaW50ICkgKSAmJiB0cmlhbmdsZS5jb250YWluc1BvaW50KCBwb2ludCApICkge1xuXG5cdFx0XHRpZiAoIHRhcmdldCApIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggcG9pbnQgKTtcblx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBwb2ludCApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRmdW5jdGlvbiBpbnRlcnNlY3RTZWdtZW50UG9pbnQoIHNlZ21lbnRUcmksIHBvaW50VHJpLCB0YXJnZXQgKSB7XG5cblx0XHRjb25zdCBzZWdtZW50ID0gc2VnbWVudFRyaS5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRjb25zdCBwb2ludCA9IHBvaW50VHJpLmE7XG5cblx0XHRzZWdtZW50LmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0cnVlLCB0bXBWZWMgKTtcblxuXHRcdGlmICggcG9pbnQuZGlzdGFuY2VUb1NxdWFyZWQoIHRtcFZlYyApIDwgWkVST19FUFNJTE9OX1NRUiApIHtcblxuXHRcdFx0aWYgKCB0YXJnZXQgKSB7XG5cblx0XHRcdFx0dGFyZ2V0LnN0YXJ0LmNvcHkoIHBvaW50ICk7XG5cdFx0XHRcdHRhcmdldC5lbmQuY29weSggcG9pbnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHR9XG5cblx0ZnVuY3Rpb24gaGFuZGxlRGVnZW5lcmF0ZUNhc2VzKCBzZWxmLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApIHtcblxuXHRcdGlmICggc2VsZi5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0XHQvLyBUT0RPOiByZXBsYWNlIHdpdGggTGluZS5kaXN0YW5jZVNxVG9MaW5lMyBhZnRlciByMTc5XG5cdFx0XHRcdGNvbnN0IHNlZ21lbnQxID0gc2VsZi5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRcdFx0Y29uc3Qgc2VnbWVudDIgPSBvdGhlci5kZWdlbmVyYXRlU2VnbWVudDtcblx0XHRcdFx0Y29uc3QgZGVsdGExID0gZGlyMTtcblx0XHRcdFx0Y29uc3QgZGVsdGEyID0gZGlyMjtcblx0XHRcdFx0c2VnbWVudDEuZGVsdGEoIGRlbHRhMSApO1xuXHRcdFx0XHRzZWdtZW50Mi5kZWx0YSggZGVsdGEyICk7XG5cdFx0XHRcdGNvbnN0IHN0YXJ0RGVsdGEgPSB0bXBWZWMuc3ViVmVjdG9ycyggc2VnbWVudDIuc3RhcnQsIHNlZ21lbnQxLnN0YXJ0ICk7XG5cblx0XHRcdFx0Y29uc3QgZGVub20gPSBkZWx0YTEueCAqIGRlbHRhMi55IC0gZGVsdGExLnkgKiBkZWx0YTIueDtcblx0XHRcdFx0aWYgKCBpc05lYXJaZXJvKCBkZW5vbSApICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRjb25zdCB0ID0gKCBzdGFydERlbHRhLnggKiBkZWx0YTIueSAtIHN0YXJ0RGVsdGEueSAqIGRlbHRhMi54ICkgLyBkZW5vbTtcblx0XHRcdFx0Y29uc3QgdSA9IC0gKCBkZWx0YTEueCAqIHN0YXJ0RGVsdGEueSAtIGRlbHRhMS55ICogc3RhcnREZWx0YS54ICkgLyBkZW5vbTtcblxuXHRcdFx0XHRpZiAoIHQgPCAwIHx8IHQgPiAxIHx8IHUgPCAwIHx8IHUgPiAxICkge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRjb25zdCB6MSA9IHNlZ21lbnQxLnN0YXJ0LnogKyBkZWx0YTEueiAqIHQ7XG5cdFx0XHRcdGNvbnN0IHoyID0gc2VnbWVudDIuc3RhcnQueiArIGRlbHRhMi56ICogdTtcblxuXHRcdFx0XHRpZiAoIGlzTmVhclplcm8oIHoxIC0gejIgKSApIHtcblxuXHRcdFx0XHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggc2VnbWVudDEuc3RhcnQgKS5hZGRTY2FsZWRWZWN0b3IoIGRlbHRhMSwgdCApO1xuXHRcdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBzZWdtZW50MS5zdGFydCApLmFkZFNjYWxlZFZlY3RvciggZGVsdGExLCB0ICk7XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fSBlbHNlIGlmICggb3RoZXIuaXNEZWdlbmVyYXRlSW50b1BvaW50ICkge1xuXG5cdFx0XHRcdHJldHVybiBpbnRlcnNlY3RTZWdtZW50UG9pbnQoIHNlbGYsIG90aGVyLCB0YXJnZXQgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRyZXR1cm4gaW50ZXJzZWN0VHJpYW5nbGVTZWdtZW50KCBvdGhlciwgc2VsZiwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2UgaWYgKCBzZWxmLmlzRGVnZW5lcmF0ZUludG9Qb2ludCApIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgKSB7XG5cblx0XHRcdFx0aWYgKCBvdGhlci5hLmRpc3RhbmNlVG9TcXVhcmVkKCBzZWxmLmEgKSA8IFpFUk9fRVBTSUxPTl9TUVIgKSB7XG5cblx0XHRcdFx0XHRpZiAoIHRhcmdldCApIHtcblxuXHRcdFx0XHRcdFx0dGFyZ2V0LnN0YXJ0LmNvcHkoIHNlbGYuYSApO1xuXHRcdFx0XHRcdFx0dGFyZ2V0LmVuZC5jb3B5KCBzZWxmLmEgKTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2UgaWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvU2VnbWVudCApIHtcblxuXHRcdFx0XHRyZXR1cm4gaW50ZXJzZWN0U2VnbWVudFBvaW50KCBvdGhlciwgc2VsZiwgdGFyZ2V0ICk7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlUG9pbnQoIG90aGVyLCBzZWxmLCB0YXJnZXQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0aWYgKCBvdGhlci5pc0RlZ2VuZXJhdGVJbnRvUG9pbnQgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlUG9pbnQoIHNlbGYsIG90aGVyLCB0YXJnZXQgKTtcblxuXHRcdFx0fSBlbHNlIGlmICggb3RoZXIuaXNEZWdlbmVyYXRlSW50b1NlZ21lbnQgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGludGVyc2VjdFRyaWFuZ2xlU2VnbWVudCggc2VsZiwgb3RoZXIsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblxuXHRcdFx0fSAvKiBlbHNlIHRoaXMgaXMgYSBnZW5lcmFsIHRyaWFuZ2xlLXRyYWluZ2xlIGNhc2UsIHNvIHJldHVybiB1bmRlZmluZWQgKi9cblxuXHRcdH1cblxuXHR9XG5cblx0LyogVE9ETzogSWYgdGhlIHRyaWFuZ2xlcyBhcmUgY29wbGFuYXIgYW5kIGludGVyc2VjdGluZyB0aGUgdGFyZ2V0IGlzIG5vbnNlbnNpY2FsLiBJdCBzaG91bGQgYXQgbGVhc3Rcblx0ICogYmUgYSBsaW5lIGNvbnRhaW5lZCBieSBib3RoIHRyaWFuZ2xlcyBpZiBub3QgYSBkaWZmZXJlbnQgc3BlY2lhbCBjYXNlIHNvbWVob3cgcmVwcmVzZW50ZWQgaW4gdGhlIHJldHVybiByZXN1bHQuXG5cdCAqXG5cdCAqIEdlbmVyYWwgdHJpYW5nbGUgaW50ZXJzZWN0aW9uIGNvZGUgaXMgYmFzZWQgb24gTW9sbGVyJ3MgYWxnb3JpdGhtIGZyb20gaGVyZTogaHR0cHM6Ly93ZWIuc3RhbmZvcmQuZWR1L2NsYXNzL2NzMjc3L3Jlc291cmNlcy9wYXBlcnMvTW9sbGVyMTk5N2IucGRmXG5cdCAqIFJlZmVyZW5jZSBpbXBsZW1lbnRhdGlvbiBmcm9tIGhlcmU6IGh0dHBzOi8vZ2l0aHViLmNvbS9lcmljaDY2Ni9qZ3QtY29kZS9ibG9iL21hc3Rlci9Wb2x1bWVfMDgvTnVtYmVyXzEvU2hlbjIwMDMvdHJpX3RyaV90ZXN0L2luY2x1ZGUvTW9sbGVyOTcuYyNMNTcwXG5cdCAqIEFsbCBkZWdlbmVyYWNpZXMgYXJlIGhhbmRsZWQgYmVmb3JlIHRoZSBnZW5lcmFsIGFsZ29yaXRobS5cblx0ICogQ29wbGFuYXIgY2hlY2sgaXMgZGlmZmVyZW50IGZyb20gTW9sbGVyJ3MgYW5kIGJhc2VkIG9uIFNBVCB0ZXN0cy5cblx0ICovXG5cdHJldHVybiBmdW5jdGlvbiBpbnRlcnNlY3RzVHJpYW5nbGUoIG90aGVyLCB0YXJnZXQgPSBudWxsLCBzdXBwcmVzc0xvZyA9IGZhbHNlICkge1xuXG5cdFx0aWYgKCB0aGlzLm5lZWRzVXBkYXRlICkge1xuXG5cdFx0XHR0aGlzLnVwZGF0ZSgpO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCAhIG90aGVyLmlzRXh0ZW5kZWRUcmlhbmdsZSApIHtcblxuXHRcdFx0c2FUcmkyLmNvcHkoIG90aGVyICk7XG5cdFx0XHRzYVRyaTIudXBkYXRlKCk7XG5cdFx0XHRvdGhlciA9IHNhVHJpMjtcblxuXHRcdH0gZWxzZSBpZiAoIG90aGVyLm5lZWRzVXBkYXRlICkge1xuXG5cdFx0XHRvdGhlci51cGRhdGUoKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IHJlcyA9IGhhbmRsZURlZ2VuZXJhdGVDYXNlcyggdGhpcywgb3RoZXIsIHRhcmdldCwgc3VwcHJlc3NMb2cgKTtcblx0XHRpZiAoIHJlcyAhPT0gdW5kZWZpbmVkICkge1xuXG5cdFx0XHRyZXR1cm4gcmVzO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcGxhbmUxID0gdGhpcy5wbGFuZTtcblx0XHRjb25zdCBwbGFuZTIgPSBvdGhlci5wbGFuZTtcblxuXHRcdGxldCBhMURpc3QgPSBwbGFuZTIuZGlzdGFuY2VUb1BvaW50KCB0aGlzLmEgKTtcblx0XHRsZXQgYjFEaXN0ID0gcGxhbmUyLmRpc3RhbmNlVG9Qb2ludCggdGhpcy5iICk7XG5cdFx0bGV0IGMxRGlzdCA9IHBsYW5lMi5kaXN0YW5jZVRvUG9pbnQoIHRoaXMuYyApO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBhMURpc3QgKSApXG5cdFx0XHRhMURpc3QgPSAwO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBiMURpc3QgKSApXG5cdFx0XHRiMURpc3QgPSAwO1xuXG5cdFx0aWYgKCBpc05lYXJaZXJvKCBjMURpc3QgKSApXG5cdFx0XHRjMURpc3QgPSAwO1xuXG5cdFx0Y29uc3QgYTFiMURpc3QgPSBhMURpc3QgKiBiMURpc3Q7XG5cdFx0Y29uc3QgYTFjMURpc3QgPSBhMURpc3QgKiBjMURpc3Q7XG5cdFx0aWYgKCBhMWIxRGlzdCA+IDAgJiYgYTFjMURpc3QgPiAwICkge1xuXG5cdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHR9XG5cblx0XHRsZXQgYTJEaXN0ID0gcGxhbmUxLmRpc3RhbmNlVG9Qb2ludCggb3RoZXIuYSApO1xuXHRcdGxldCBiMkRpc3QgPSBwbGFuZTEuZGlzdGFuY2VUb1BvaW50KCBvdGhlci5iICk7XG5cdFx0bGV0IGMyRGlzdCA9IHBsYW5lMS5kaXN0YW5jZVRvUG9pbnQoIG90aGVyLmMgKTtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYTJEaXN0ICkgKVxuXHRcdFx0YTJEaXN0ID0gMDtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYjJEaXN0ICkgKVxuXHRcdFx0YjJEaXN0ID0gMDtcblxuXHRcdGlmICggaXNOZWFyWmVybyggYzJEaXN0ICkgKVxuXHRcdFx0YzJEaXN0ID0gMDtcblxuXHRcdGNvbnN0IGEyYjJEaXN0ID0gYTJEaXN0ICogYjJEaXN0O1xuXHRcdGNvbnN0IGEyYzJEaXN0ID0gYTJEaXN0ICogYzJEaXN0O1xuXHRcdGlmICggYTJiMkRpc3QgPiAwICYmIGEyYzJEaXN0ID4gMCApIHtcblxuXHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0fVxuXG5cdFx0ZGlyMS5jb3B5KCBwbGFuZTEubm9ybWFsICk7XG5cdFx0ZGlyMi5jb3B5KCBwbGFuZTIubm9ybWFsICk7XG5cdFx0Y29uc3QgaW50ZXJzZWN0aW9uTGluZSA9IGRpcjEuY3Jvc3MoIGRpcjIgKTtcblxuXHRcdGxldCBjb21wb25lbnRJbmRleCA9IDA7XG5cdFx0bGV0IG1heENvbXBvbmVudCA9IE1hdGguYWJzKCBpbnRlcnNlY3Rpb25MaW5lLnggKTtcblx0XHRjb25zdCBjb21wMSA9IE1hdGguYWJzKCBpbnRlcnNlY3Rpb25MaW5lLnkgKTtcblx0XHRpZiAoIGNvbXAxID4gbWF4Q29tcG9uZW50ICkge1xuXG5cdFx0XHRtYXhDb21wb25lbnQgPSBjb21wMTtcblx0XHRcdGNvbXBvbmVudEluZGV4ID0gMTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGNvbXAyID0gTWF0aC5hYnMoIGludGVyc2VjdGlvbkxpbmUueiApO1xuXHRcdGlmICggY29tcDIgPiBtYXhDb21wb25lbnQgKSB7XG5cblx0XHRcdGNvbXBvbmVudEluZGV4ID0gMjtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGtleSA9IGNvbXBvbmVudEtleXNbIGNvbXBvbmVudEluZGV4IF07XG5cdFx0Y29uc3QgYTFQcm9qID0gdGhpcy5hWyBrZXkgXTtcblx0XHRjb25zdCBiMVByb2ogPSB0aGlzLmJbIGtleSBdO1xuXHRcdGNvbnN0IGMxUHJvaiA9IHRoaXMuY1sga2V5IF07XG5cblx0XHRjb25zdCBhMlByb2ogPSBvdGhlci5hWyBrZXkgXTtcblx0XHRjb25zdCBiMlByb2ogPSBvdGhlci5iWyBrZXkgXTtcblx0XHRjb25zdCBjMlByb2ogPSBvdGhlci5jWyBrZXkgXTtcblxuXHRcdGlmICggZmluZEludGVyc2VjdGlvbkxpbmVCb3VuZHMoIHRoaXMsIGExUHJvaiwgYjFQcm9qLCBjMVByb2osIGExYjFEaXN0LCBhMWMxRGlzdCwgYTFEaXN0LCBiMURpc3QsIGMxRGlzdCwgYm91bmRzMSwgZWRnZTEgKSApIHtcblxuXHRcdFx0cmV0dXJuIGNvcGxhbmFySW50ZXJzZWN0c1RyaWFuZ2xlKCB0aGlzLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBmaW5kSW50ZXJzZWN0aW9uTGluZUJvdW5kcyggb3RoZXIsIGEyUHJvaiwgYjJQcm9qLCBjMlByb2osIGEyYjJEaXN0LCBhMmMyRGlzdCwgYTJEaXN0LCBiMkRpc3QsIGMyRGlzdCwgYm91bmRzMiwgZWRnZTIgKSApIHtcblxuXHRcdFx0cmV0dXJuIGNvcGxhbmFySW50ZXJzZWN0c1RyaWFuZ2xlKCB0aGlzLCBvdGhlciwgdGFyZ2V0LCBzdXBwcmVzc0xvZyApO1xuXG5cdFx0fVxuXG5cdFx0aWYgKCBib3VuZHMxLnkgPCBib3VuZHMxLnggKSB7XG5cblx0XHRcdGNvbnN0IHRtcCA9IGJvdW5kczEueTtcblx0XHRcdGJvdW5kczEueSA9IGJvdW5kczEueDtcblx0XHRcdGJvdW5kczEueCA9IHRtcDtcblxuXHRcdFx0dGVtcFBvaW50LmNvcHkoIGVkZ2UxLnN0YXJ0ICk7XG5cdFx0XHRlZGdlMS5zdGFydC5jb3B5KCBlZGdlMS5lbmQgKTtcblx0XHRcdGVkZ2UxLmVuZC5jb3B5KCB0ZW1wUG9pbnQgKTtcblxuXHRcdH1cblxuXHRcdGlmICggYm91bmRzMi55IDwgYm91bmRzMi54ICkge1xuXG5cdFx0XHRjb25zdCB0bXAgPSBib3VuZHMyLnk7XG5cdFx0XHRib3VuZHMyLnkgPSBib3VuZHMyLng7XG5cdFx0XHRib3VuZHMyLnggPSB0bXA7XG5cblx0XHRcdHRlbXBQb2ludC5jb3B5KCBlZGdlMi5zdGFydCApO1xuXHRcdFx0ZWRnZTIuc3RhcnQuY29weSggZWRnZTIuZW5kICk7XG5cdFx0XHRlZGdlMi5lbmQuY29weSggdGVtcFBvaW50ICk7XG5cblx0XHR9XG5cblx0XHRpZiAoIGJvdW5kczEueSA8IGJvdW5kczIueCB8fCBib3VuZHMyLnkgPCBib3VuZHMxLnggKSB7XG5cblx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdH1cblxuXHRcdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0XHRpZiAoIGJvdW5kczIueCA+IGJvdW5kczEueCApIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggZWRnZTIuc3RhcnQgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0YXJnZXQuc3RhcnQuY29weSggZWRnZTEuc3RhcnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRpZiAoIGJvdW5kczIueSA8IGJvdW5kczEueSApIHtcblxuXHRcdFx0XHR0YXJnZXQuZW5kLmNvcHkoIGVkZ2UyLmVuZCApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHRhcmdldC5lbmQuY29weSggZWRnZTEuZW5kICk7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdHJldHVybiB0cnVlO1xuXG5cdH07XG5cbn0gKSgpO1xuXG5cbi8qKlxuICogUmV0dXJucyB0aGUgZGlzdGFuY2UgdG8gdGhlIHByb3ZpZGVkIHBvaW50LlxuICogQGZ1bmN0aW9uXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IHBvaW50XG4gKiBAcmV0dXJucyB7bnVtYmVyfVxuICovXG5FeHRlbmRlZFRyaWFuZ2xlLnByb3RvdHlwZS5kaXN0YW5jZVRvUG9pbnQgPSAoIGZ1bmN0aW9uICgpIHtcblxuXHRjb25zdCB0YXJnZXQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0cmV0dXJuIGZ1bmN0aW9uIGRpc3RhbmNlVG9Qb2ludCggcG9pbnQgKSB7XG5cblx0XHR0aGlzLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0YXJnZXQgKTtcblx0XHRyZXR1cm4gcG9pbnQuZGlzdGFuY2VUbyggdGFyZ2V0ICk7XG5cblx0fTtcblxufSApKCk7XG5cblxuLyoqXG4gKiBSZXR1cm5zIHRoZSBkaXN0YW5jZSB0byB0aGUgcHJvdmlkZWQgdHJpYW5nbGUuXG4gKiBAZnVuY3Rpb25cbiAqIEBwYXJhbSB7VHJpYW5nbGV9IG90aGVyXG4gKiBAcGFyYW0ge1ZlY3RvcjN9IFt0YXJnZXQxXVxuICogQHBhcmFtIHtWZWN0b3IzfSBbdGFyZ2V0Ml1cbiAqIEByZXR1cm5zIHtudW1iZXJ9XG4gKi9cbkV4dGVuZGVkVHJpYW5nbGUucHJvdG90eXBlLmRpc3RhbmNlVG9UcmlhbmdsZSA9ICggZnVuY3Rpb24gKCkge1xuXG5cdGNvbnN0IHBvaW50ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHBvaW50MiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBjb3JuZXJGaWVsZHMgPSBbICdhJywgJ2InLCAnYycgXTtcblx0Y29uc3QgbGluZTEgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdGNvbnN0IGxpbmUyID0gLyogQF9fUFVSRV9fICovIG5ldyBMaW5lMygpO1xuXG5cdHJldHVybiBmdW5jdGlvbiBkaXN0YW5jZVRvVHJpYW5nbGUoIG90aGVyLCB0YXJnZXQxID0gbnVsbCwgdGFyZ2V0MiA9IG51bGwgKSB7XG5cblx0XHRjb25zdCBsaW5lVGFyZ2V0ID0gdGFyZ2V0MSB8fCB0YXJnZXQyID8gbGluZTEgOiBudWxsO1xuXHRcdC8vIGBpbnRlcnNlY3RzVHJpYW5nbGVgIHJldHVybnMgYSB6ZXJvLWxlbmd0aCBzZWdtZW50IGZvciBjb3BsYW5hclxuXHRcdC8vIGludGVyc2VjdGluZyB0cmlhbmdsZXMsIHdoaWNoIGlzIGZpbmUgZm9yIG91ciBwdXJwb3NlcyBoZXJlLiBXZVxuXHRcdC8vIGRvbid0IG5lZWQgdGhlIHNlZ21lbnQgaXRzZWxmIGluIHRoaXMgZnVuY3Rpb24uIFNvIHdlIGNhbiBzdXBwcmVzc1xuXHRcdC8vIHRoZSB3YXJuaW5nIGFib3V0IGNvcGxhbmFyIHRyaWFuZ2xlcy5cblx0XHRpZiAoIHRoaXMuaW50ZXJzZWN0c1RyaWFuZ2xlKCBvdGhlciwgbGluZVRhcmdldCwgdHJ1ZSApICkge1xuXG5cdFx0XHRpZiAoIHRhcmdldDEgfHwgdGFyZ2V0MiApIHtcblxuXHRcdFx0XHRpZiAoIHRhcmdldDEgKSBsaW5lVGFyZ2V0LmdldENlbnRlciggdGFyZ2V0MSApO1xuXHRcdFx0XHRpZiAoIHRhcmdldDIgKSBsaW5lVGFyZ2V0LmdldENlbnRlciggdGFyZ2V0MiApO1xuXG5cdFx0XHR9XG5cblx0XHRcdHJldHVybiAwO1xuXG5cdFx0fVxuXG5cdFx0bGV0IGNsb3Nlc3REaXN0YW5jZVNxID0gSW5maW5pdHk7XG5cblx0XHQvLyBjaGVjayBhbGwgcG9pbnQgZGlzdGFuY2VzXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0bGV0IGRpc3Q7XG5cdFx0XHRjb25zdCBmaWVsZCA9IGNvcm5lckZpZWxkc1sgaSBdO1xuXHRcdFx0Y29uc3Qgb3RoZXJWZWMgPSBvdGhlclsgZmllbGQgXTtcblx0XHRcdHRoaXMuY2xvc2VzdFBvaW50VG9Qb2ludCggb3RoZXJWZWMsIHBvaW50ICk7XG5cblx0XHRcdGRpc3QgPSBvdGhlclZlYy5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQgKTtcblxuXHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRpZiAoIHRhcmdldDEgKSB0YXJnZXQxLmNvcHkoIHBvaW50ICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggb3RoZXJWZWMgKTtcblxuXHRcdFx0fVxuXG5cblx0XHRcdGNvbnN0IHRoaXNWZWMgPSB0aGlzWyBmaWVsZCBdO1xuXHRcdFx0b3RoZXIuY2xvc2VzdFBvaW50VG9Qb2ludCggdGhpc1ZlYywgcG9pbnQgKTtcblxuXHRcdFx0ZGlzdCA9IHRoaXNWZWMuZGlzdGFuY2VUb1NxdWFyZWQoIHBvaW50ICk7XG5cblx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVNxID0gZGlzdDtcblx0XHRcdFx0aWYgKCB0YXJnZXQxICkgdGFyZ2V0MS5jb3B5KCB0aGlzVmVjICk7XG5cdFx0XHRcdGlmICggdGFyZ2V0MiApIHRhcmdldDIuY29weSggcG9pbnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0Y29uc3QgZjExID0gY29ybmVyRmllbGRzWyBpIF07XG5cdFx0XHRjb25zdCBmMTIgPSBjb3JuZXJGaWVsZHNbICggaSArIDEgKSAlIDMgXTtcblx0XHRcdGxpbmUxLnNldCggdGhpc1sgZjExIF0sIHRoaXNbIGYxMiBdICk7XG5cdFx0XHRmb3IgKCBsZXQgaTIgPSAwOyBpMiA8IDM7IGkyICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGYyMSA9IGNvcm5lckZpZWxkc1sgaTIgXTtcblx0XHRcdFx0Y29uc3QgZjIyID0gY29ybmVyRmllbGRzWyAoIGkyICsgMSApICUgMyBdO1xuXHRcdFx0XHRsaW5lMi5zZXQoIG90aGVyWyBmMjEgXSwgb3RoZXJbIGYyMiBdICk7XG5cblx0XHRcdFx0Y2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGxpbmUxLCBsaW5lMiwgcG9pbnQsIHBvaW50MiApO1xuXG5cdFx0XHRcdGNvbnN0IGRpc3QgPSBwb2ludC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQyICk7XG5cdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZVNxICkge1xuXG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0O1xuXHRcdFx0XHRcdGlmICggdGFyZ2V0MSApIHRhcmdldDEuY29weSggcG9pbnQgKTtcblx0XHRcdFx0XHRpZiAoIHRhcmdldDIgKSB0YXJnZXQyLmNvcHkoIHBvaW50MiApO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIE1hdGguc3FydCggY2xvc2VzdERpc3RhbmNlU3EgKTtcblxuXHR9O1xuXG59ICkoKTtcbiIsICJpbXBvcnQgeyBWZWN0b3IzLCBWZWN0b3IyLCBQbGFuZSwgTGluZTMgfSBmcm9tICd0aHJlZSc7XG5cbmV4cG9ydCBjb25zdCBjbG9zZXN0UG9pbnRMaW5lVG9MaW5lID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Ly8gaHR0cHM6Ly9naXRodWIuY29tL2p1ai9NYXRoR2VvTGliL2Jsb2IvbWFzdGVyL3NyYy9HZW9tZXRyeS9MaW5lLmNwcCNMNTZcblx0Y29uc3QgZGlyMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCBkaXIyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHYwMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50TGluZVRvTGluZSggbDEsIGwyLCByZXN1bHQgKSB7XG5cblx0XHRjb25zdCB2MCA9IGwxLnN0YXJ0O1xuXHRcdGNvbnN0IHYxMCA9IGRpcjE7XG5cdFx0Y29uc3QgdjIgPSBsMi5zdGFydDtcblx0XHRjb25zdCB2MzIgPSBkaXIyO1xuXG5cdFx0djAyLnN1YlZlY3RvcnMoIHYwLCB2MiApO1xuXHRcdGRpcjEuc3ViVmVjdG9ycyggbDEuZW5kLCBsMS5zdGFydCApO1xuXHRcdGRpcjIuc3ViVmVjdG9ycyggbDIuZW5kLCBsMi5zdGFydCApO1xuXG5cdFx0Ly8gZmxvYXQgZDAyMzIgPSB2MDIuRG90KHYzMik7XG5cdFx0Y29uc3QgZDAyMzIgPSB2MDIuZG90KCB2MzIgKTtcblxuXHRcdC8vIGZsb2F0IGQzMjEwID0gdjMyLkRvdCh2MTApO1xuXHRcdGNvbnN0IGQzMjEwID0gdjMyLmRvdCggdjEwICk7XG5cblx0XHQvLyBmbG9hdCBkMzIzMiA9IHYzMi5Eb3QodjMyKTtcblx0XHRjb25zdCBkMzIzMiA9IHYzMi5kb3QoIHYzMiApO1xuXG5cdFx0Ly8gZmxvYXQgZDAyMTAgPSB2MDIuRG90KHYxMCk7XG5cdFx0Y29uc3QgZDAyMTAgPSB2MDIuZG90KCB2MTAgKTtcblxuXHRcdC8vIGZsb2F0IGQxMDEwID0gdjEwLkRvdCh2MTApO1xuXHRcdGNvbnN0IGQxMDEwID0gdjEwLmRvdCggdjEwICk7XG5cblx0XHQvLyBmbG9hdCBkZW5vbSA9IGQxMDEwKmQzMjMyIC0gZDMyMTAqZDMyMTA7XG5cdFx0Y29uc3QgZGVub20gPSBkMTAxMCAqIGQzMjMyIC0gZDMyMTAgKiBkMzIxMDtcblxuXHRcdGxldCBkLCBkMjtcblx0XHRpZiAoIGRlbm9tICE9PSAwICkge1xuXG5cdFx0XHRkID0gKCBkMDIzMiAqIGQzMjEwIC0gZDAyMTAgKiBkMzIzMiApIC8gZGVub207XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRkID0gMDtcblxuXHRcdH1cblxuXHRcdGQyID0gKCBkMDIzMiArIGQgKiBkMzIxMCApIC8gZDMyMzI7XG5cblx0XHRyZXN1bHQueCA9IGQ7XG5cdFx0cmVzdWx0LnkgPSBkMjtcblxuXHR9O1xuXG59ICkoKTtcblxuZXhwb3J0IGNvbnN0IGNsb3Nlc3RQb2ludHNTZWdtZW50VG9TZWdtZW50ID0gKCBmdW5jdGlvbiAoKSB7XG5cblx0Ly8gaHR0cHM6Ly9naXRodWIuY29tL2p1ai9NYXRoR2VvTGliL2Jsb2IvbWFzdGVyL3NyYy9HZW9tZXRyeS9MaW5lU2VnbWVudC5jcHAjTDE4N1xuXHRjb25zdCBwYXJhbVJlc3VsdCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMigpO1xuXHRjb25zdCB0ZW1wMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRjb25zdCB0ZW1wMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXHRyZXR1cm4gZnVuY3Rpb24gY2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQoIGwxLCBsMiwgdGFyZ2V0MSwgdGFyZ2V0MiApIHtcblxuXHRcdGNsb3Nlc3RQb2ludExpbmVUb0xpbmUoIGwxLCBsMiwgcGFyYW1SZXN1bHQgKTtcblxuXHRcdGxldCBkID0gcGFyYW1SZXN1bHQueDtcblx0XHRsZXQgZDIgPSBwYXJhbVJlc3VsdC55O1xuXHRcdGlmICggZCA+PSAwICYmIGQgPD0gMSAmJiBkMiA+PSAwICYmIGQyIDw9IDEgKSB7XG5cblx0XHRcdGwxLmF0KCBkLCB0YXJnZXQxICk7XG5cdFx0XHRsMi5hdCggZDIsIHRhcmdldDIgKTtcblxuXHRcdFx0cmV0dXJuO1xuXG5cdFx0fSBlbHNlIGlmICggZCA+PSAwICYmIGQgPD0gMSApIHtcblxuXHRcdFx0Ly8gT25seSBkMiBpcyBvdXQgb2YgYm91bmRzLlxuXHRcdFx0aWYgKCBkMiA8IDAgKSB7XG5cblx0XHRcdFx0bDIuYXQoIDAsIHRhcmdldDIgKTtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRsMi5hdCggMSwgdGFyZ2V0MiApO1xuXG5cdFx0XHR9XG5cblx0XHRcdGwxLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHRhcmdldDIsIHRydWUsIHRhcmdldDEgKTtcblx0XHRcdHJldHVybjtcblxuXHRcdH0gZWxzZSBpZiAoIGQyID49IDAgJiYgZDIgPD0gMSApIHtcblxuXHRcdFx0Ly8gT25seSBkIGlzIG91dCBvZiBib3VuZHMuXG5cdFx0XHRpZiAoIGQgPCAwICkge1xuXG5cdFx0XHRcdGwxLmF0KCAwLCB0YXJnZXQxICk7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0bDEuYXQoIDEsIHRhcmdldDEgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsMi5jbG9zZXN0UG9pbnRUb1BvaW50KCB0YXJnZXQxLCB0cnVlLCB0YXJnZXQyICk7XG5cdFx0XHRyZXR1cm47XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHQvLyBCb3RoIHUgYW5kIHUyIGFyZSBvdXQgb2YgYm91bmRzLlxuXHRcdFx0bGV0IHA7XG5cdFx0XHRpZiAoIGQgPCAwICkge1xuXG5cdFx0XHRcdHAgPSBsMS5zdGFydDtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRwID0gbDEuZW5kO1xuXG5cdFx0XHR9XG5cblx0XHRcdGxldCBwMjtcblx0XHRcdGlmICggZDIgPCAwICkge1xuXG5cdFx0XHRcdHAyID0gbDIuc3RhcnQ7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cDIgPSBsMi5lbmQ7XG5cblx0XHRcdH1cblxuXHRcdFx0Y29uc3QgY2xvc2VzdFBvaW50ID0gdGVtcDE7XG5cdFx0XHRjb25zdCBjbG9zZXN0UG9pbnQyID0gdGVtcDI7XG5cdFx0XHRsMS5jbG9zZXN0UG9pbnRUb1BvaW50KCBwMiwgdHJ1ZSwgdGVtcDEgKTtcblx0XHRcdGwyLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHAsIHRydWUsIHRlbXAyICk7XG5cblx0XHRcdGlmICggY2xvc2VzdFBvaW50LmRpc3RhbmNlVG9TcXVhcmVkKCBwMiApIDw9IGNsb3Nlc3RQb2ludDIuZGlzdGFuY2VUb1NxdWFyZWQoIHAgKSApIHtcblxuXHRcdFx0XHR0YXJnZXQxLmNvcHkoIGNsb3Nlc3RQb2ludCApO1xuXHRcdFx0XHR0YXJnZXQyLmNvcHkoIHAyICk7XG5cdFx0XHRcdHJldHVybjtcblxuXHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHR0YXJnZXQxLmNvcHkoIHAgKTtcblx0XHRcdFx0dGFyZ2V0Mi5jb3B5KCBjbG9zZXN0UG9pbnQyICk7XG5cdFx0XHRcdHJldHVybjtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdH07XG5cbn0gKSgpO1xuXG5cbmV4cG9ydCBjb25zdCBzcGhlcmVJbnRlcnNlY3RUcmlhbmdsZSA9ICggZnVuY3Rpb24gKCkge1xuXG5cdC8vIGh0dHBzOi8vc3RhY2tvdmVyZmxvdy5jb20vcXVlc3Rpb25zLzM0MDQzOTU1L2RldGVjdC1jb2xsaXNpb24tYmV0d2Vlbi1zcGhlcmUtYW5kLXRyaWFuZ2xlLWluLXRocmVlLWpzXG5cdGNvbnN0IGNsb3Nlc3RQb2ludFRlbXAgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblx0Y29uc3QgcHJvamVjdGVkUG9pbnRUZW1wID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cdGNvbnN0IHBsYW5lVGVtcCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgUGxhbmUoKTtcblx0Y29uc3QgbGluZVRlbXAgPSAvKiBAX19QVVJFX18gKi8gbmV3IExpbmUzKCk7XG5cdHJldHVybiBmdW5jdGlvbiBzcGhlcmVJbnRlcnNlY3RUcmlhbmdsZSggc3BoZXJlLCB0cmlhbmdsZSApIHtcblxuXHRcdGNvbnN0IHsgcmFkaXVzLCBjZW50ZXIgfSA9IHNwaGVyZTtcblx0XHRjb25zdCB7IGEsIGIsIGMgfSA9IHRyaWFuZ2xlO1xuXG5cdFx0Ly8gcGhhc2UgMVxuXHRcdGxpbmVUZW1wLnN0YXJ0ID0gYTtcblx0XHRsaW5lVGVtcC5lbmQgPSBiO1xuXHRcdGNvbnN0IGNsb3Nlc3RQb2ludDEgPSBsaW5lVGVtcC5jbG9zZXN0UG9pbnRUb1BvaW50KCBjZW50ZXIsIHRydWUsIGNsb3Nlc3RQb2ludFRlbXAgKTtcblx0XHRpZiAoIGNsb3Nlc3RQb2ludDEuZGlzdGFuY2VUbyggY2VudGVyICkgPD0gcmFkaXVzICkgcmV0dXJuIHRydWU7XG5cblx0XHRsaW5lVGVtcC5zdGFydCA9IGE7XG5cdFx0bGluZVRlbXAuZW5kID0gYztcblx0XHRjb25zdCBjbG9zZXN0UG9pbnQyID0gbGluZVRlbXAuY2xvc2VzdFBvaW50VG9Qb2ludCggY2VudGVyLCB0cnVlLCBjbG9zZXN0UG9pbnRUZW1wICk7XG5cdFx0aWYgKCBjbG9zZXN0UG9pbnQyLmRpc3RhbmNlVG8oIGNlbnRlciApIDw9IHJhZGl1cyApIHJldHVybiB0cnVlO1xuXG5cdFx0bGluZVRlbXAuc3RhcnQgPSBiO1xuXHRcdGxpbmVUZW1wLmVuZCA9IGM7XG5cdFx0Y29uc3QgY2xvc2VzdFBvaW50MyA9IGxpbmVUZW1wLmNsb3Nlc3RQb2ludFRvUG9pbnQoIGNlbnRlciwgdHJ1ZSwgY2xvc2VzdFBvaW50VGVtcCApO1xuXHRcdGlmICggY2xvc2VzdFBvaW50My5kaXN0YW5jZVRvKCBjZW50ZXIgKSA8PSByYWRpdXMgKSByZXR1cm4gdHJ1ZTtcblxuXHRcdC8vIHBoYXNlIDJcblx0XHRjb25zdCBwbGFuZSA9IHRyaWFuZ2xlLmdldFBsYW5lKCBwbGFuZVRlbXAgKTtcblx0XHRjb25zdCBkcCA9IE1hdGguYWJzKCBwbGFuZS5kaXN0YW5jZVRvUG9pbnQoIGNlbnRlciApICk7XG5cdFx0aWYgKCBkcCA8PSByYWRpdXMgKSB7XG5cblx0XHRcdGNvbnN0IHBwID0gcGxhbmUucHJvamVjdFBvaW50KCBjZW50ZXIsIHByb2plY3RlZFBvaW50VGVtcCApO1xuXHRcdFx0Y29uc3QgY3AgPSB0cmlhbmdsZS5jb250YWluc1BvaW50KCBwcCApO1xuXHRcdFx0aWYgKCBjcCApIHJldHVybiB0cnVlO1xuXG5cdFx0fVxuXG5cdFx0cmV0dXJuIGZhbHNlO1xuXG5cdH07XG5cbn0gKSgpO1xuIiwgImltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnO1xuaW1wb3J0IHsgUHJpbWl0aXZlUG9vbCB9IGZyb20gJy4vUHJpbWl0aXZlUG9vbC5qcyc7XG5cbmNsYXNzIEV4dGVuZGVkVHJpYW5nbGVQb29sQmFzZSBleHRlbmRzIFByaW1pdGl2ZVBvb2wge1xuXG5cdGNvbnN0cnVjdG9yKCkge1xuXG5cdFx0c3VwZXIoICgpID0+IG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCkgKTtcblxuXHR9XG5cbn1cblxuZXhwb3J0IGNvbnN0IEV4dGVuZGVkVHJpYW5nbGVQb29sID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlUG9vbEJhc2UoKTtcbiIsICJpbXBvcnQgeyBWZWN0b3IzIH0gZnJvbSAndGhyZWUnO1xuXG5jb25zdCB0ZW1wID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXG5leHBvcnQgZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9Qb2ludChcblx0YnZoLFxuXHRwb2ludCxcblx0dGFyZ2V0ID0geyB9LFxuXHRtaW5UaHJlc2hvbGQgPSAwLFxuXHRtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSxcbikge1xuXG5cdC8vIGVhcmx5IG91dCBpZiB1bmRlciBtaW5UaHJlc2hvbGRcblx0Ly8gc2tpcCBjaGVja2luZyBpZiBvdmVyIG1heFRocmVzaG9sZFxuXHQvLyBzZXQgbWluVGhyZXNob2xkID0gbWF4VGhyZXNob2xkIHRvIHF1aWNrbHkgY2hlY2sgaWYgYSBwb2ludCBpcyB3aXRoaW4gYSB0aHJlc2hvbGRcblx0Ly8gcmV0dXJucyBJbmZpbml0eSBpZiBubyB2YWx1ZSBmb3VuZFxuXHRjb25zdCBtaW5UaHJlc2hvbGRTcSA9IG1pblRocmVzaG9sZCAqIG1pblRocmVzaG9sZDtcblx0Y29uc3QgbWF4VGhyZXNob2xkU3EgPSBtYXhUaHJlc2hvbGQgKiBtYXhUaHJlc2hvbGQ7XG5cdGxldCBjbG9zZXN0RGlzdGFuY2VTcSA9IEluZmluaXR5O1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSBudWxsO1xuXHRidmguc2hhcGVjYXN0KFxuXG5cdFx0e1xuXG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyOiBib3ggPT4ge1xuXG5cdFx0XHRcdHRlbXAuY29weSggcG9pbnQgKS5jbGFtcCggYm94Lm1pbiwgYm94Lm1heCApO1xuXHRcdFx0XHRyZXR1cm4gdGVtcC5kaXN0YW5jZVRvU3F1YXJlZCggcG9pbnQgKTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c0JvdW5kczogKCBib3gsIGlzTGVhZiwgc2NvcmUgKSA9PiB7XG5cblx0XHRcdFx0cmV0dXJuIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlU3EgJiYgc2NvcmUgPCBtYXhUaHJlc2hvbGRTcTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c1RyaWFuZ2xlOiAoIHRyaSwgdHJpSW5kZXggKSA9PiB7XG5cblx0XHRcdFx0dHJpLmNsb3Nlc3RQb2ludFRvUG9pbnQoIHBvaW50LCB0ZW1wICk7XG5cdFx0XHRcdGNvbnN0IGRpc3RTcSA9IHBvaW50LmRpc3RhbmNlVG9TcXVhcmVkKCB0ZW1wICk7XG5cdFx0XHRcdGlmICggZGlzdFNxIDwgY2xvc2VzdERpc3RhbmNlU3EgKSB7XG5cblx0XHRcdFx0XHR0ZW1wMS5jb3B5KCB0ZW1wICk7XG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlU3EgPSBkaXN0U3E7XG5cdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSB0cmlJbmRleDtcblxuXHRcdFx0XHR9XG5cblx0XHRcdFx0aWYgKCBkaXN0U3EgPCBtaW5UaHJlc2hvbGRTcSApIHtcblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9LFxuXG5cdFx0fVxuXG5cdCk7XG5cblx0aWYgKCBjbG9zZXN0RGlzdGFuY2VTcSA9PT0gSW5maW5pdHkgKSByZXR1cm4gbnVsbDtcblxuXHRjb25zdCBjbG9zZXN0RGlzdGFuY2UgPSBNYXRoLnNxcnQoIGNsb3Nlc3REaXN0YW5jZVNxICk7XG5cblx0aWYgKCAhIHRhcmdldC5wb2ludCApIHRhcmdldC5wb2ludCA9IHRlbXAxLmNsb25lKCk7XG5cdGVsc2UgdGFyZ2V0LnBvaW50LmNvcHkoIHRlbXAxICk7XG5cdHRhcmdldC5kaXN0YW5jZSA9IGNsb3Nlc3REaXN0YW5jZSxcblx0dGFyZ2V0LmZhY2VJbmRleCA9IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4O1xuXG5cdHJldHVybiB0YXJnZXQ7XG5cbn1cbiIsICJpbXBvcnQgeyBWZWN0b3IzLCBWZWN0b3IyLCBUcmlhbmdsZSwgRG91YmxlU2lkZSwgQmFja1NpZGUsIFJFVklTSU9OIH0gZnJvbSAndGhyZWUnO1xuXG5jb25zdCBJU19HVF9SRVZJU0lPTl8xNjkgPSBwYXJzZUludCggUkVWSVNJT04gKSA+PSAxNjk7XG5jb25zdCBJU19MVF9SRVZJU0lPTl8xNjEgPSBwYXJzZUludCggUkVWSVNJT04gKSA8PSAxNjE7XG5cbi8vIFJpcHBlZCBhbmQgbW9kaWZpZWQgRnJvbSBUSFJFRS5qcyBNZXNoIHJheWNhc3Rcbi8vIGh0dHBzOi8vZ2l0aHViLmNvbS9tcmRvb2IvdGhyZWUuanMvYmxvYi8wYWE4N2M5OTlmZTYxZTIxNmMxMTMzZmJhN2E5NTc3MmI1MDNlZGRmL3NyYy9vYmplY3RzL01lc2guanMjTDExNVxuY29uc3QgX3ZBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfdkIgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IF92QyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuXG5jb25zdCBfdXZBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCBfdXZCID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCBfdXZDID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cbmNvbnN0IF9ub3JtYWxBID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCBfbm9ybWFsQiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgX25vcm1hbEMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuY29uc3QgX2ludGVyc2VjdGlvblBvaW50ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5mdW5jdGlvbiBjaGVja0ludGVyc2VjdGlvbiggcmF5LCBwQSwgcEIsIHBDLCBwb2ludCwgc2lkZSwgbmVhciwgZmFyICkge1xuXG5cdGxldCBpbnRlcnNlY3Q7XG5cdGlmICggc2lkZSA9PT0gQmFja1NpZGUgKSB7XG5cblx0XHRpbnRlcnNlY3QgPSByYXkuaW50ZXJzZWN0VHJpYW5nbGUoIHBDLCBwQiwgcEEsIHRydWUsIHBvaW50ICk7XG5cblx0fSBlbHNlIHtcblxuXHRcdGludGVyc2VjdCA9IHJheS5pbnRlcnNlY3RUcmlhbmdsZSggcEEsIHBCLCBwQywgc2lkZSAhPT0gRG91YmxlU2lkZSwgcG9pbnQgKTtcblxuXHR9XG5cblx0aWYgKCBpbnRlcnNlY3QgPT09IG51bGwgKSByZXR1cm4gbnVsbDtcblxuXHRjb25zdCBkaXN0YW5jZSA9IHJheS5vcmlnaW4uZGlzdGFuY2VUbyggcG9pbnQgKTtcblxuXHRpZiAoIGRpc3RhbmNlIDwgbmVhciB8fCBkaXN0YW5jZSA+IGZhciApIHJldHVybiBudWxsO1xuXG5cdHJldHVybiB7XG5cblx0XHRkaXN0YW5jZTogZGlzdGFuY2UsXG5cdFx0cG9pbnQ6IHBvaW50LmNsb25lKCksXG5cblx0fTtcblxufVxuXG5mdW5jdGlvbiBjaGVja0J1ZmZlckdlb21ldHJ5SW50ZXJzZWN0aW9uKCByYXksIHBvc2l0aW9uLCBub3JtYWwsIHV2LCB1djEsIGEsIGIsIGMsIHNpZGUsIG5lYXIsIGZhciApIHtcblxuXHRfdkEuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggcG9zaXRpb24sIGEgKTtcblx0X3ZCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHBvc2l0aW9uLCBiICk7XG5cdF92Qy5mcm9tQnVmZmVyQXR0cmlidXRlKCBwb3NpdGlvbiwgYyApO1xuXG5cdGNvbnN0IGludGVyc2VjdGlvbiA9IGNoZWNrSW50ZXJzZWN0aW9uKCByYXksIF92QSwgX3ZCLCBfdkMsIF9pbnRlcnNlY3Rpb25Qb2ludCwgc2lkZSwgbmVhciwgZmFyICk7XG5cblx0aWYgKCBpbnRlcnNlY3Rpb24gKSB7XG5cblx0XHRpZiAoIHV2ICkge1xuXG5cdFx0XHRfdXZBLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBhICk7XG5cdFx0XHRfdXZCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBiICk7XG5cdFx0XHRfdXZDLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2LCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi51diA9IG5ldyBWZWN0b3IyKCk7XG5cdFx0XHRjb25zdCByZXMgPSBUcmlhbmdsZS5nZXRJbnRlcnBvbGF0aW9uKCBfaW50ZXJzZWN0aW9uUG9pbnQsIF92QSwgX3ZCLCBfdkMsIF91dkEsIF91dkIsIF91dkMsIGludGVyc2VjdGlvbi51diApO1xuXHRcdFx0aWYgKCAhIElTX0dUX1JFVklTSU9OXzE2OSApIHtcblxuXHRcdFx0XHRpbnRlcnNlY3Rpb24udXYgPSByZXM7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdGlmICggdXYxICkge1xuXG5cdFx0XHRfdXZBLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2MSwgYSApO1xuXHRcdFx0X3V2Qi5mcm9tQnVmZmVyQXR0cmlidXRlKCB1djEsIGIgKTtcblx0XHRcdF91dkMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggdXYxLCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi51djEgPSBuZXcgVmVjdG9yMigpO1xuXHRcdFx0Y29uc3QgcmVzID0gVHJpYW5nbGUuZ2V0SW50ZXJwb2xhdGlvbiggX2ludGVyc2VjdGlvblBvaW50LCBfdkEsIF92QiwgX3ZDLCBfdXZBLCBfdXZCLCBfdXZDLCBpbnRlcnNlY3Rpb24udXYxICk7XG5cdFx0XHRpZiAoICEgSVNfR1RfUkVWSVNJT05fMTY5ICkge1xuXG5cdFx0XHRcdGludGVyc2VjdGlvbi51djEgPSByZXM7XG5cblx0XHRcdH1cblxuXHRcdFx0aWYgKCBJU19MVF9SRVZJU0lPTl8xNjEgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0aW9uLnV2MiA9IGludGVyc2VjdGlvbi51djE7XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHRcdGlmICggbm9ybWFsICkge1xuXG5cdFx0XHRfbm9ybWFsQS5mcm9tQnVmZmVyQXR0cmlidXRlKCBub3JtYWwsIGEgKTtcblx0XHRcdF9ub3JtYWxCLmZyb21CdWZmZXJBdHRyaWJ1dGUoIG5vcm1hbCwgYiApO1xuXHRcdFx0X25vcm1hbEMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggbm9ybWFsLCBjICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi5ub3JtYWwgPSBuZXcgVmVjdG9yMygpO1xuXHRcdFx0Y29uc3QgcmVzID0gVHJpYW5nbGUuZ2V0SW50ZXJwb2xhdGlvbiggX2ludGVyc2VjdGlvblBvaW50LCBfdkEsIF92QiwgX3ZDLCBfbm9ybWFsQSwgX25vcm1hbEIsIF9ub3JtYWxDLCBpbnRlcnNlY3Rpb24ubm9ybWFsICk7XG5cdFx0XHRpZiAoIGludGVyc2VjdGlvbi5ub3JtYWwuZG90KCByYXkuZGlyZWN0aW9uICkgPiAwICkge1xuXG5cdFx0XHRcdGludGVyc2VjdGlvbi5ub3JtYWwubXVsdGlwbHlTY2FsYXIoIC0gMSApO1xuXG5cdFx0XHR9XG5cblx0XHRcdGlmICggISBJU19HVF9SRVZJU0lPTl8xNjkgKSB7XG5cblx0XHRcdFx0aW50ZXJzZWN0aW9uLm5vcm1hbCA9IHJlcztcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Y29uc3QgZmFjZSA9IHtcblx0XHRcdGE6IGEsXG5cdFx0XHRiOiBiLFxuXHRcdFx0YzogYyxcblx0XHRcdG5vcm1hbDogbmV3IFZlY3RvcjMoKSxcblx0XHRcdG1hdGVyaWFsSW5kZXg6IDBcblx0XHR9O1xuXG5cdFx0VHJpYW5nbGUuZ2V0Tm9ybWFsKCBfdkEsIF92QiwgX3ZDLCBmYWNlLm5vcm1hbCApO1xuXG5cdFx0aW50ZXJzZWN0aW9uLmZhY2UgPSBmYWNlO1xuXHRcdGludGVyc2VjdGlvbi5mYWNlSW5kZXggPSBhO1xuXG5cdFx0aWYgKCBJU19HVF9SRVZJU0lPTl8xNjkgKSB7XG5cblx0XHRcdGNvbnN0IGJhcnljb29yZCA9IG5ldyBWZWN0b3IzKCk7XG5cdFx0XHRUcmlhbmdsZS5nZXRCYXJ5Y29vcmQoIF9pbnRlcnNlY3Rpb25Qb2ludCwgX3ZBLCBfdkIsIF92QywgYmFyeWNvb3JkICk7XG5cblx0XHRcdGludGVyc2VjdGlvbi5iYXJ5Y29vcmQgPSBiYXJ5Y29vcmQ7XG5cblx0XHR9XG5cblx0fVxuXG5cdHJldHVybiBpbnRlcnNlY3Rpb247XG5cbn1cblxuZnVuY3Rpb24gZ2V0U2lkZSggbWF0ZXJpYWxPclNpZGUgKSB7XG5cblx0cmV0dXJuIG1hdGVyaWFsT3JTaWRlICYmIG1hdGVyaWFsT3JTaWRlLmlzTWF0ZXJpYWwgPyBtYXRlcmlhbE9yU2lkZS5zaWRlIDogbWF0ZXJpYWxPclNpZGU7XG5cbn1cblxuLy8gaHR0cHM6Ly9naXRodWIuY29tL21yZG9vYi90aHJlZS5qcy9ibG9iLzBhYTg3Yzk5OWZlNjFlMjE2YzExMzNmYmE3YTk1NzcyYjUwM2VkZGYvc3JjL29iamVjdHMvTWVzaC5qcyNMMjU4XG5leHBvcnQgZnVuY3Rpb24gaW50ZXJzZWN0VHJpKCBnZW9tZXRyeSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgdHJpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgdHJpT2Zmc2V0ID0gdHJpICogMztcblx0bGV0IGEgPSB0cmlPZmZzZXQgKyAwO1xuXHRsZXQgYiA9IHRyaU9mZnNldCArIDE7XG5cdGxldCBjID0gdHJpT2Zmc2V0ICsgMjtcblxuXHRjb25zdCB7IGluZGV4LCBncm91cHMgfSA9IGdlb21ldHJ5O1xuXHRpZiAoIGdlb21ldHJ5LmluZGV4ICkge1xuXG5cdFx0YSA9IGluZGV4LmdldFgoIGEgKTtcblx0XHRiID0gaW5kZXguZ2V0WCggYiApO1xuXHRcdGMgPSBpbmRleC5nZXRYKCBjICk7XG5cblx0fVxuXG5cdGNvbnN0IHsgcG9zaXRpb24sIG5vcm1hbCwgdXYsIHV2MSB9ID0gZ2VvbWV0cnkuYXR0cmlidXRlcztcblx0aWYgKCBBcnJheS5pc0FycmF5KCBtYXRlcmlhbE9yU2lkZSApICkge1xuXG5cdFx0Ly8gY2hlY2sgd2hpY2ggZ3JvdXBzIGEgdHJpYW5nbGUgaXMgcHJlc2VudCBpbiBhbmQgcnVuIHRoZSBpbnRlcnNlY3Rpb25zXG5cdFx0Ly8gVE9ETzogd2Ugc2hvdWxkbid0IG5lZWQgdG8gcnVuIGFuZCBpbnRlcnNlY3Rpb24gdGVzdCBtdWx0aXBsZSB0aW1lc1xuXHRcdGNvbnN0IGZpcnN0SW5kZXggPSB0cmkgKiAzO1xuXHRcdGZvciAoIGxldCBpID0gMCwgbCA9IGdyb3Vwcy5sZW5ndGg7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRjb25zdCB7IHN0YXJ0LCBjb3VudCwgbWF0ZXJpYWxJbmRleCB9ID0gZ3JvdXBzWyBpIF07XG5cdFx0XHRpZiAoIGZpcnN0SW5kZXggPj0gc3RhcnQgJiYgZmlyc3RJbmRleCA8IHN0YXJ0ICsgY291bnQgKSB7XG5cblx0XHRcdFx0Y29uc3Qgc2lkZSA9IGdldFNpZGUoIG1hdGVyaWFsT3JTaWRlWyBtYXRlcmlhbEluZGV4IF0gKTtcblx0XHRcdFx0Y29uc3QgaW50ZXJzZWN0aW9uID0gY2hlY2tCdWZmZXJHZW9tZXRyeUludGVyc2VjdGlvbiggcmF5LCBwb3NpdGlvbiwgbm9ybWFsLCB1diwgdXYxLCBhLCBiLCBjLCBzaWRlLCBuZWFyLCBmYXIgKTtcblx0XHRcdFx0aWYgKCBpbnRlcnNlY3Rpb24gKSB7XG5cblx0XHRcdFx0XHRpbnRlcnNlY3Rpb24uZmFjZUluZGV4ID0gdHJpO1xuXHRcdFx0XHRcdGludGVyc2VjdGlvbi5mYWNlLm1hdGVyaWFsSW5kZXggPSBtYXRlcmlhbEluZGV4O1xuXG5cdFx0XHRcdFx0aWYgKCBpbnRlcnNlY3Rpb25zICkge1xuXG5cdFx0XHRcdFx0XHRpbnRlcnNlY3Rpb25zLnB1c2goIGludGVyc2VjdGlvbiApO1xuXG5cdFx0XHRcdFx0fSBlbHNlIHtcblxuXHRcdFx0XHRcdFx0cmV0dXJuIGludGVyc2VjdGlvbjtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9IGVsc2Uge1xuXG5cdFx0Ly8gcnVuIHRoZSBpbnRlcnNlY3Rpb24gZm9yIHRoZSBzaW5nbGUgbWF0ZXJpYWxcblx0XHRjb25zdCBzaWRlID0gZ2V0U2lkZSggbWF0ZXJpYWxPclNpZGUgKTtcblx0XHRjb25zdCBpbnRlcnNlY3Rpb24gPSBjaGVja0J1ZmZlckdlb21ldHJ5SW50ZXJzZWN0aW9uKCByYXksIHBvc2l0aW9uLCBub3JtYWwsIHV2LCB1djEsIGEsIGIsIGMsIHNpZGUsIG5lYXIsIGZhciApO1xuXHRcdGlmICggaW50ZXJzZWN0aW9uICkge1xuXG5cdFx0XHRpbnRlcnNlY3Rpb24uZmFjZUluZGV4ID0gdHJpO1xuXHRcdFx0aW50ZXJzZWN0aW9uLmZhY2UubWF0ZXJpYWxJbmRleCA9IDA7XG5cblx0XHRcdGlmICggaW50ZXJzZWN0aW9ucyApIHtcblxuXHRcdFx0XHRpbnRlcnNlY3Rpb25zLnB1c2goIGludGVyc2VjdGlvbiApO1xuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdHJldHVybiBpbnRlcnNlY3Rpb247XG5cblx0XHRcdH1cblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIG51bGw7XG5cbn1cbiIsICIvKiogQGltcG9ydCB7IEJ1ZmZlckdlb21ldHJ5IH0gZnJvbSAndGhyZWUnICovXG5pbXBvcnQgeyBWZWN0b3IyLCBWZWN0b3IzLCBUcmlhbmdsZSB9IGZyb20gJ3RocmVlJztcblxuLy8gc2V0cyB0aGUgdmVydGljZXMgb2YgdHJpYW5nbGUgYHRyaWAgd2l0aCB0aGUgMyB2ZXJ0aWNlcyBhZnRlciBpXG5leHBvcnQgZnVuY3Rpb24gc2V0VHJpYW5nbGUoIHRyaSwgaSwgaW5kZXgsIHBvcyApIHtcblxuXHRjb25zdCB0YSA9IHRyaS5hO1xuXHRjb25zdCB0YiA9IHRyaS5iO1xuXHRjb25zdCB0YyA9IHRyaS5jO1xuXG5cdGxldCBpMCA9IGk7XG5cdGxldCBpMSA9IGkgKyAxO1xuXHRsZXQgaTIgPSBpICsgMjtcblx0aWYgKCBpbmRleCApIHtcblxuXHRcdGkwID0gaW5kZXguZ2V0WCggaTAgKTtcblx0XHRpMSA9IGluZGV4LmdldFgoIGkxICk7XG5cdFx0aTIgPSBpbmRleC5nZXRYKCBpMiApO1xuXG5cdH1cblxuXHR0YS54ID0gcG9zLmdldFgoIGkwICk7XG5cdHRhLnkgPSBwb3MuZ2V0WSggaTAgKTtcblx0dGEueiA9IHBvcy5nZXRaKCBpMCApO1xuXG5cdHRiLnggPSBwb3MuZ2V0WCggaTEgKTtcblx0dGIueSA9IHBvcy5nZXRZKCBpMSApO1xuXHR0Yi56ID0gcG9zLmdldFooIGkxICk7XG5cblx0dGMueCA9IHBvcy5nZXRYKCBpMiApO1xuXHR0Yy55ID0gcG9zLmdldFkoIGkyICk7XG5cdHRjLnogPSBwb3MuZ2V0WiggaTIgKTtcblxufVxuXG5jb25zdCB0ZW1wVjEgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXBWMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcFYzID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wVVYxID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCB0ZW1wVVYyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5jb25zdCB0ZW1wVVYzID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IyKCk7XG5cbi8qKlxuICogQHR5cGVkZWYge09iamVjdH0gSGl0VHJpYW5nbGVJbmZvXG4gKiBAcHJvcGVydHkge3sgYTogbnVtYmVyLCBiOiBudW1iZXIsIGM6IG51bWJlciwgbWF0ZXJpYWxJbmRleDogbnVtYmVyLCBub3JtYWw6IFZlY3RvcjMgfX0gZmFjZVxuICogICBUcmlhbmdsZSB2ZXJ0ZXggaW5kaWNlcywgbWF0ZXJpYWwgaW5kZXgsIGFuZCBmYWNlIG5vcm1hbC5cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yMnxudWxsfSB1diAtIFVWIGNvb3JkaW5hdGVzIGF0IHRoZSBoaXQgcG9pbnQsIG9yIGBudWxsYCBpZiBubyBVViBhdHRyaWJ1dGUgaXMgcHJlc2VudC5cbiAqIEBwcm9wZXJ0eSB7VmVjdG9yM30gYmFyeWNvb3JkIC0gQmFyeWNlbnRyaWMgY29vcmRpbmF0ZXMgb2YgdGhlIGhpdCBwb2ludCB3aXRoaW4gdGhlIHRyaWFuZ2xlLlxuICovXG5cbi8qKlxuICogQ29tcHV0ZXMgaGl0LXBvaW50IGluZm9ybWF0aW9uIGZvciBhIHBvaW50IG9uIGEgdHJpYW5nbGUgd2l0aGluIGEgYEJ1ZmZlckdlb21ldHJ5YC4gUmV0dXJuc1xuICogdGhlIGZhY2UgdmVydGV4IGluZGljZXMsIGZhY2Ugbm9ybWFsLCBtYXRlcmlhbCBpbmRleCwgVVYgY29vcmRpbmF0ZXMsIGFuZCBiYXJ5Y2VudHJpYyBjb29yZGluYXRlcy5cbiAqIFVzZWZ1bCBmb3IgcmV0cmlldmluZyBkZXRhaWxlZCBoaXQgZGF0YSBhZnRlciBhIGNhbGwgdG8gYE1lc2hCVkguY2xvc2VzdFBvaW50VG9Qb2ludGAgb3JcbiAqIGBNZXNoQlZILmNsb3Nlc3RQb2ludFRvR2VvbWV0cnlgLlxuICpcbiAqIEBzZWN0aW9uIEZ1bmN0aW9uc1xuICogQHBhcmFtIHtWZWN0b3IzfSBwb2ludCAtIFRoZSBwb2ludCBvbiB0aGUgdHJpYW5nbGUgc3VyZmFjZSAoaW4gdGhlIGdlb21ldHJ5J3MgbG9jYWwgc3BhY2UpLlxuICogQHBhcmFtIHtCdWZmZXJHZW9tZXRyeX0gZ2VvbWV0cnkgLSBUaGUgZ2VvbWV0cnkgY29udGFpbmluZyB0aGUgdHJpYW5nbGUuXG4gKiBAcGFyYW0ge251bWJlcn0gdHJpYW5nbGVJbmRleCAtIFRoZSBpbmRleCBvZiB0aGUgdHJpYW5nbGUgd2l0aGluIHRoZSBnZW9tZXRyeS5cbiAqIEBwYXJhbSB7SGl0VHJpYW5nbGVJbmZvfSBbdGFyZ2V0XSAtIE9wdGlvbmFsIG9iamVjdCB0byB3cml0ZSByZXN1bHRzIGludG8uIFJldXNlcyBleGlzdGluZ1xuICogICBgZmFjZWAsIGB1dmAsIGFuZCBgYmFyeWNvb3JkYCBzdWItb2JqZWN0cyBpZiBwcmVzZW50LlxuICogQHJldHVybnMge0hpdFRyaWFuZ2xlSW5mb31cbiAqL1xuZXhwb3J0IGZ1bmN0aW9uIGdldFRyaWFuZ2xlSGl0UG9pbnRJbmZvKCBwb2ludCwgZ2VvbWV0cnksIHRyaWFuZ2xlSW5kZXgsIHRhcmdldCApIHtcblxuXHRjb25zdCBpbmRpY2VzID0gZ2VvbWV0cnkuZ2V0SW5kZXgoKS5hcnJheTtcblx0Y29uc3QgcG9zaXRpb25zID0gZ2VvbWV0cnkuZ2V0QXR0cmlidXRlKCAncG9zaXRpb24nICk7XG5cdGNvbnN0IHV2cyA9IGdlb21ldHJ5LmdldEF0dHJpYnV0ZSggJ3V2JyApO1xuXG5cdGNvbnN0IGEgPSBpbmRpY2VzWyB0cmlhbmdsZUluZGV4ICogMyBdO1xuXHRjb25zdCBiID0gaW5kaWNlc1sgdHJpYW5nbGVJbmRleCAqIDMgKyAxIF07XG5cdGNvbnN0IGMgPSBpbmRpY2VzWyB0cmlhbmdsZUluZGV4ICogMyArIDIgXTtcblxuXHR0ZW1wVjEuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggcG9zaXRpb25zLCBhICk7XG5cdHRlbXBWMi5mcm9tQnVmZmVyQXR0cmlidXRlKCBwb3NpdGlvbnMsIGIgKTtcblx0dGVtcFYzLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHBvc2l0aW9ucywgYyApO1xuXG5cdC8vIGZpbmQgdGhlIGFzc29jaWF0ZWQgbWF0ZXJpYWwgaW5kZXhcblx0bGV0IG1hdGVyaWFsSW5kZXggPSAwO1xuXHRjb25zdCBncm91cHMgPSBnZW9tZXRyeS5ncm91cHM7XG5cdGNvbnN0IGZpcnN0VmVydGV4SW5kZXggPSB0cmlhbmdsZUluZGV4ICogMztcblx0Zm9yICggbGV0IGkgPSAwLCBsID0gZ3JvdXBzLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRjb25zdCBncm91cCA9IGdyb3Vwc1sgaSBdO1xuXHRcdGNvbnN0IHsgc3RhcnQsIGNvdW50IH0gPSBncm91cDtcblx0XHRpZiAoIGZpcnN0VmVydGV4SW5kZXggPj0gc3RhcnQgJiYgZmlyc3RWZXJ0ZXhJbmRleCA8IHN0YXJ0ICsgY291bnQgKSB7XG5cblx0XHRcdG1hdGVyaWFsSW5kZXggPSBncm91cC5tYXRlcmlhbEluZGV4O1xuXHRcdFx0YnJlYWs7XG5cblx0XHR9XG5cblx0fVxuXG5cdC8vIGV4dHJhY3QgYmFyeWNvb3JkXG5cdGNvbnN0IGJhcnljb29yZCA9IHRhcmdldCAmJiB0YXJnZXQuYmFyeWNvb3JkID8gdGFyZ2V0LmJhcnljb29yZCA6IG5ldyBWZWN0b3IzKCk7XG5cdFRyaWFuZ2xlLmdldEJhcnljb29yZCggcG9pbnQsIHRlbXBWMSwgdGVtcFYyLCB0ZW1wVjMsIGJhcnljb29yZCApO1xuXG5cdC8vIGV4dHJhY3QgdXZzXG5cdGxldCB1diA9IG51bGw7XG5cdGlmICggdXZzICkge1xuXG5cdFx0dGVtcFVWMS5mcm9tQnVmZmVyQXR0cmlidXRlKCB1dnMsIGEgKTtcblx0XHR0ZW1wVVYyLmZyb21CdWZmZXJBdHRyaWJ1dGUoIHV2cywgYiApO1xuXHRcdHRlbXBVVjMuZnJvbUJ1ZmZlckF0dHJpYnV0ZSggdXZzLCBjICk7XG5cblx0XHRpZiAoIHRhcmdldCAmJiB0YXJnZXQudXYgKSB1diA9IHRhcmdldC51djtcblx0XHRlbHNlIHV2ID0gbmV3IFZlY3RvcjIoKTtcblxuXHRcdFRyaWFuZ2xlLmdldEludGVycG9sYXRpb24oIHBvaW50LCB0ZW1wVjEsIHRlbXBWMiwgdGVtcFYzLCB0ZW1wVVYxLCB0ZW1wVVYyLCB0ZW1wVVYzLCB1diApO1xuXG5cdH1cblxuXHQvLyBhZGp1c3QgdGhlIHByb3ZpZGVkIHRhcmdldCBvciBjcmVhdGUgYSBuZXcgb25lXG5cdGlmICggdGFyZ2V0ICkge1xuXG5cdFx0aWYgKCAhIHRhcmdldC5mYWNlICkgdGFyZ2V0LmZhY2UgPSB7IH07XG5cdFx0dGFyZ2V0LmZhY2UuYSA9IGE7XG5cdFx0dGFyZ2V0LmZhY2UuYiA9IGI7XG5cdFx0dGFyZ2V0LmZhY2UuYyA9IGM7XG5cdFx0dGFyZ2V0LmZhY2UubWF0ZXJpYWxJbmRleCA9IG1hdGVyaWFsSW5kZXg7XG5cdFx0aWYgKCAhIHRhcmdldC5mYWNlLm5vcm1hbCApIHRhcmdldC5mYWNlLm5vcm1hbCA9IG5ldyBWZWN0b3IzKCk7XG5cdFx0VHJpYW5nbGUuZ2V0Tm9ybWFsKCB0ZW1wVjEsIHRlbXBWMiwgdGVtcFYzLCB0YXJnZXQuZmFjZS5ub3JtYWwgKTtcblxuXHRcdGlmICggdXYgKSB0YXJnZXQudXYgPSB1djtcblx0XHR0YXJnZXQuYmFyeWNvb3JkID0gYmFyeWNvb3JkO1xuXG5cdFx0cmV0dXJuIHRhcmdldDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0cmV0dXJuIHtcblx0XHRcdGZhY2U6IHtcblx0XHRcdFx0YTogYSxcblx0XHRcdFx0YjogYixcblx0XHRcdFx0YzogYyxcblx0XHRcdFx0bWF0ZXJpYWxJbmRleDogbWF0ZXJpYWxJbmRleCxcblx0XHRcdFx0bm9ybWFsOiBUcmlhbmdsZS5nZXROb3JtYWwoIHRlbXBWMSwgdGVtcFYyLCB0ZW1wVjMsIG5ldyBWZWN0b3IzKCkgKVxuXHRcdFx0fSxcblx0XHRcdHV2OiB1dixcblx0XHRcdGJhcnljb29yZDogYmFyeWNvb3JkLFxuXHRcdH07XG5cblx0fVxuXG59XG4iLCAiaW1wb3J0IHsgaW50ZXJzZWN0VHJpIH0gZnJvbSAnLi4vLi4vdXRpbHMvVGhyZWVSYXlJbnRlcnNlY3RVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaXRlcmF0aW9uVXRpbHMudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RUcmlzKCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIGludGVyc2VjdGlvbnMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cblx0XHRpbnRlcnNlY3RUcmkoIGdlb21ldHJ5LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKTtcblxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBpbnRlcnNlY3RDbG9zZXN0VHJpKCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0bGV0IGRpc3QgPSBJbmZpbml0eTtcblx0bGV0IHJlcyA9IG51bGw7XG5cdGZvciAoIGxldCBpID0gb2Zmc2V0LCBlbmQgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGVuZDsgaSArKyApIHtcblxuXHRcdGxldCBpbnRlcnNlY3Rpb247XG5cblx0XHRpbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RUcmkoIGdlb21ldHJ5LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpLCBudWxsLCBuZWFyLCBmYXIgKTtcblxuXG5cdFx0aWYgKCBpbnRlcnNlY3Rpb24gJiYgaW50ZXJzZWN0aW9uLmRpc3RhbmNlIDwgZGlzdCApIHtcblxuXHRcdFx0cmVzID0gaW50ZXJzZWN0aW9uO1xuXHRcdFx0ZGlzdCA9IGludGVyc2VjdGlvbi5kaXN0YW5jZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIHJlcztcblxufVxuXG5mdW5jdGlvbiBpdGVyYXRlT3ZlclRyaWFuZ2xlcyhcblx0b2Zmc2V0LFxuXHRjb3VudCxcblx0YnZoLFxuXHRpbnRlcnNlY3RzVHJpYW5nbGVGdW5jLFxuXHRjb250YWluZWQsXG5cdGRlcHRoLFxuXHR0cmlhbmdsZVxuKSB7XG5cblx0Y29uc3QgeyBnZW9tZXRyeSB9ID0gYnZoO1xuXHRjb25zdCB7IGluZGV4IH0gPSBnZW9tZXRyeTtcblx0Y29uc3QgcG9zID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRsZXQgdHJpO1xuXG5cdFx0dHJpID0gaTtcblxuXHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgdHJpICogMywgaW5kZXgsIHBvcyApO1xuXHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdGlmICggaW50ZXJzZWN0c1RyaWFuZ2xlRnVuYyggdHJpYW5nbGUsIHRyaSwgY29udGFpbmVkLCBkZXB0aCApICkge1xuXG5cdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIGZhbHNlO1xuXG59XG5cbmV4cG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmksIGludGVyc2VjdFRyaXMsIGl0ZXJhdGVPdmVyVHJpYW5nbGVzIH07XG4iLCAiaW1wb3J0IHsgVUlOVDMyX1BFUl9OT0RFLCBCWVRFU19QRVJfTk9ERSB9IGZyb20gJy4uL0NvbnN0YW50cy5qcyc7XG5pbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cbi8qIFRoaXMgZmlsZSBpcyBnZW5lcmF0ZWQgZnJvbSBcInJlZml0LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuZnVuY3Rpb24gcmVmaXQoIGJ2aCwgbm9kZUluZGljZXMgPSBudWxsICkge1xuXG5cdGlmICggbm9kZUluZGljZXMgJiYgQXJyYXkuaXNBcnJheSggbm9kZUluZGljZXMgKSApIHtcblxuXHRcdG5vZGVJbmRpY2VzID0gbmV3IFNldCggbm9kZUluZGljZXMgKTtcblxuXHR9XG5cblx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdGNvbnN0IGluZGV4QXJyID0gZ2VvbWV0cnkuaW5kZXggPyBnZW9tZXRyeS5pbmRleC5hcnJheSA6IG51bGw7XG5cdGNvbnN0IHBvc0F0dHIgPSBnZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdGxldCBidWZmZXIsIHVpbnQzMkFycmF5LCB1aW50MTZBcnJheSwgZmxvYXQzMkFycmF5O1xuXHRsZXQgYnl0ZU9mZnNldCA9IDA7XG5cdGNvbnN0IHJvb3RzID0gYnZoLl9yb290cztcblx0Zm9yICggbGV0IGkgPSAwLCBsID0gcm9vdHMubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdGJ1ZmZlciA9IHJvb3RzWyBpIF07XG5cdFx0dWludDMyQXJyYXkgPSBuZXcgVWludDMyQXJyYXkoIGJ1ZmZlciApO1xuXHRcdHVpbnQxNkFycmF5ID0gbmV3IFVpbnQxNkFycmF5KCBidWZmZXIgKTtcblx0XHRmbG9hdDMyQXJyYXkgPSBuZXcgRmxvYXQzMkFycmF5KCBidWZmZXIgKTtcblxuXHRcdF90cmF2ZXJzZSggMCwgYnl0ZU9mZnNldCApO1xuXHRcdGJ5dGVPZmZzZXQgKz0gYnVmZmVyLmJ5dGVMZW5ndGg7XG5cblx0fVxuXG5cdGZ1bmN0aW9uIF90cmF2ZXJzZSggbm9kZUluZGV4MzIsIGJ5dGVPZmZzZXQsIGZvcmNlID0gZmFsc2UgKSB7XG5cblx0XHRjb25zdCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblx0XHRpZiAoIElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApICkge1xuXG5cdFx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdFx0Y29uc3QgY291bnQgPSBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblx0XHRcdGxldCBtaW54ID0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWlueSA9IEluZmluaXR5O1xuXHRcdFx0bGV0IG1pbnogPSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh4ID0gLSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh5ID0gLSBJbmZpbml0eTtcblx0XHRcdGxldCBtYXh6ID0gLSBJbmZpbml0eTtcblxuXG5cdFx0XHRmb3IgKCBsZXQgaSA9IDMgKiBvZmZzZXQsIGwgPSAzICogKCBvZmZzZXQgKyBjb3VudCApOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0XHRsZXQgaW5kZXggPSBpbmRleEFyclsgaSBdO1xuXHRcdFx0XHRjb25zdCB4ID0gcG9zQXR0ci5nZXRYKCBpbmRleCApO1xuXHRcdFx0XHRjb25zdCB5ID0gcG9zQXR0ci5nZXRZKCBpbmRleCApO1xuXHRcdFx0XHRjb25zdCB6ID0gcG9zQXR0ci5nZXRaKCBpbmRleCApO1xuXG5cdFx0XHRcdGlmICggeCA8IG1pbnggKSBtaW54ID0geDtcblx0XHRcdFx0aWYgKCB4ID4gbWF4eCApIG1heHggPSB4O1xuXG5cdFx0XHRcdGlmICggeSA8IG1pbnkgKSBtaW55ID0geTtcblx0XHRcdFx0aWYgKCB5ID4gbWF4eSApIG1heHkgPSB5O1xuXG5cdFx0XHRcdGlmICggeiA8IG1pbnogKSBtaW56ID0gejtcblx0XHRcdFx0aWYgKCB6ID4gbWF4eiApIG1heHogPSB6O1xuXG5cdFx0XHR9XG5cblxuXHRcdFx0aWYgKFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdICE9PSBtaW54IHx8XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAxIF0gIT09IG1pbnkgfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDIgXSAhPT0gbWlueiB8fFxuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gIT09IG1heHggfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDQgXSAhPT0gbWF4eSB8fFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNSBdICE9PSBtYXh6XG5cdFx0XHQpIHtcblxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdID0gbWlueDtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDEgXSA9IG1pbnk7XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAyIF0gPSBtaW56O1xuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gPSBtYXh4O1xuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNCBdID0gbWF4eTtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDUgXSA9IG1heHo7XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdFx0Ly8gdGhlIGlkZW50aWZ5aW5nIG5vZGUgaW5kaWNlcyBwcm92aWRlZCBieSB0aGUgc2hhcGVjYXN0IGZ1bmN0aW9uIGluY2x1ZGUgb2Zmc2V0cyBvZiBhbGxcblx0XHRcdC8vIHJvb3QgYnVmZmVycyB0byBndWFyYW50ZWUgdGhleSdyZSB1bmlxdWUgYmV0d2VlbiByb290cyBzbyBvZmZzZXQgbGVmdCBhbmQgcmlnaHQgaW5kaWNlcyBoZXJlLlxuXHRcdFx0bGV0IGZvcmNlQ2hpbGRyZW4gPSBmb3JjZTtcblx0XHRcdGxldCBpbmNsdWRlc0xlZnQgPSBmYWxzZTtcblx0XHRcdGxldCBpbmNsdWRlc1JpZ2h0ID0gZmFsc2U7XG5cblx0XHRcdGlmICggbm9kZUluZGljZXMgKSB7XG5cblx0XHRcdFx0Ly8gaWYgd2Ugc2VlIHRoYXQgbmVpdGhlciB0aGUgbGVmdCBvciByaWdodCBjaGlsZCBhcmUgaW5jbHVkZWQgaW4gdGhlIHNldCB0aGF0IG5lZWQgdG8gYmUgdXBkYXRlZFxuXHRcdFx0XHQvLyB0aGVuIHdlIGFzc3VtZSB0aGF0IGFsbCBjaGlsZHJlbiBuZWVkIHRvIGJlIHVwZGF0ZWQuXG5cdFx0XHRcdGlmICggISBmb3JjZUNoaWxkcmVuICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdE5vZGVJZCA9IGxlZnQgLyBVSU5UMzJfUEVSX05PREUgKyBieXRlT2Zmc2V0IC8gQllURVNfUEVSX05PREU7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHROb2RlSWQgPSByaWdodCAvIFVJTlQzMl9QRVJfTk9ERSArIGJ5dGVPZmZzZXQgLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0XHRpbmNsdWRlc0xlZnQgPSBub2RlSW5kaWNlcy5oYXMoIGxlZnROb2RlSWQgKTtcblx0XHRcdFx0XHRpbmNsdWRlc1JpZ2h0ID0gbm9kZUluZGljZXMuaGFzKCByaWdodE5vZGVJZCApO1xuXHRcdFx0XHRcdGZvcmNlQ2hpbGRyZW4gPSAhIGluY2x1ZGVzTGVmdCAmJiAhIGluY2x1ZGVzUmlnaHQ7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdGluY2x1ZGVzTGVmdCA9IHRydWU7XG5cdFx0XHRcdGluY2x1ZGVzUmlnaHQgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHRcdGNvbnN0IHRyYXZlcnNlTGVmdCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNMZWZ0O1xuXHRcdFx0Y29uc3QgdHJhdmVyc2VSaWdodCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNSaWdodDtcblxuXHRcdFx0bGV0IGxlZnRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VMZWZ0ICkge1xuXG5cdFx0XHRcdGxlZnRDaGFuZ2UgPSBfdHJhdmVyc2UoIGxlZnQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZXQgcmlnaHRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VSaWdodCApIHtcblxuXHRcdFx0XHRyaWdodENoYW5nZSA9IF90cmF2ZXJzZSggcmlnaHQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRjb25zdCBkaWRDaGFuZ2UgPSBsZWZ0Q2hhbmdlIHx8IHJpZ2h0Q2hhbmdlO1xuXHRcdFx0aWYgKCBkaWRDaGFuZ2UgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IGxlZnRfaSA9IGxlZnQgKyBpO1xuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0X2kgPSByaWdodCArIGk7XG5cdFx0XHRcdFx0Y29uc3QgbWluTGVmdFZhbHVlID0gZmxvYXQzMkFycmF5WyBsZWZ0X2kgXTtcblx0XHRcdFx0XHRjb25zdCBtYXhMZWZ0VmFsdWUgPSBmbG9hdDMyQXJyYXlbIGxlZnRfaSArIDMgXTtcblx0XHRcdFx0XHRjb25zdCBtaW5SaWdodFZhbHVlID0gZmxvYXQzMkFycmF5WyByaWdodF9pIF07XG5cdFx0XHRcdFx0Y29uc3QgbWF4UmlnaHRWYWx1ZSA9IGZsb2F0MzJBcnJheVsgcmlnaHRfaSArIDMgXTtcblxuXHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBtaW5MZWZ0VmFsdWUgPCBtaW5SaWdodFZhbHVlID8gbWluTGVmdFZhbHVlIDogbWluUmlnaHRWYWx1ZTtcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IG1heExlZnRWYWx1ZSA+IG1heFJpZ2h0VmFsdWUgPyBtYXhMZWZ0VmFsdWUgOiBtYXhSaWdodFZhbHVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gZGlkQ2hhbmdlO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByZWZpdCB9O1xuIiwgIlxuZXhwb3J0IGZ1bmN0aW9uIGludGVyc2VjdHNOb2RlQm91bmRzKCBub2RlSW5kZXgzMiwgYXJyYXksIHJheSwgbmVhciwgZmFyICkge1xuXG5cdC8vIFRoaXMgZnVuY3Rpb24gcGVyZm9ybXMgaW50ZXJzZWN0aW9uIHRlc3RzIHNpbWlsYXIgdG8gUmF5LmludGVyc2VjdEJveCBpbiB0aHJlZS5qcyxcblx0Ly8gd2l0aCB0aGUgZGlmZmVyZW5jZSB0aGF0IHRoZSBib3ggdmFsdWVzIGFyZSByZWFkIGZyb20gYW4gYXJyYXkgdG8gaW1wcm92ZSBwZXJmb3JtYW5jZS5cblxuXHRsZXQgdG1pbiwgdG1heCwgdHltaW4sIHR5bWF4LCB0em1pbiwgdHptYXg7XG5cblx0Y29uc3QgaW52ZGlyeCA9IDEgLyByYXkuZGlyZWN0aW9uLngsXG5cdFx0aW52ZGlyeSA9IDEgLyByYXkuZGlyZWN0aW9uLnksXG5cdFx0aW52ZGlyeiA9IDEgLyByYXkuZGlyZWN0aW9uLno7XG5cblx0Y29uc3Qgb3ggPSByYXkub3JpZ2luLng7XG5cdGNvbnN0IG95ID0gcmF5Lm9yaWdpbi55O1xuXHRjb25zdCBveiA9IHJheS5vcmlnaW4uejtcblxuXHRsZXQgbWlueCA9IGFycmF5WyBub2RlSW5kZXgzMiBdO1xuXHRsZXQgbWF4eCA9IGFycmF5WyBub2RlSW5kZXgzMiArIDMgXTtcblxuXHRsZXQgbWlueSA9IGFycmF5WyBub2RlSW5kZXgzMiArIDEgXTtcblx0bGV0IG1heHkgPSBhcnJheVsgbm9kZUluZGV4MzIgKyAzICsgMSBdO1xuXG5cdGxldCBtaW56ID0gYXJyYXlbIG5vZGVJbmRleDMyICsgMiBdO1xuXHRsZXQgbWF4eiA9IGFycmF5WyBub2RlSW5kZXgzMiArIDMgKyAyIF07XG5cblx0aWYgKCBpbnZkaXJ4ID49IDAgKSB7XG5cblx0XHR0bWluID0gKCBtaW54IC0gb3ggKSAqIGludmRpcng7XG5cdFx0dG1heCA9ICggbWF4eCAtIG94ICkgKiBpbnZkaXJ4O1xuXG5cdH0gZWxzZSB7XG5cblx0XHR0bWluID0gKCBtYXh4IC0gb3ggKSAqIGludmRpcng7XG5cdFx0dG1heCA9ICggbWlueCAtIG94ICkgKiBpbnZkaXJ4O1xuXG5cdH1cblxuXHRpZiAoIGludmRpcnkgPj0gMCApIHtcblxuXHRcdHR5bWluID0gKCBtaW55IC0gb3kgKSAqIGludmRpcnk7XG5cdFx0dHltYXggPSAoIG1heHkgLSBveSApICogaW52ZGlyeTtcblxuXHR9IGVsc2Uge1xuXG5cdFx0dHltaW4gPSAoIG1heHkgLSBveSApICogaW52ZGlyeTtcblx0XHR0eW1heCA9ICggbWlueSAtIG95ICkgKiBpbnZkaXJ5O1xuXG5cdH1cblxuXHRpZiAoICggdG1pbiA+IHR5bWF4ICkgfHwgKCB0eW1pbiA+IHRtYXggKSApIHJldHVybiBmYWxzZTtcblxuXHRpZiAoIHR5bWluID4gdG1pbiB8fCBpc05hTiggdG1pbiApICkgdG1pbiA9IHR5bWluO1xuXG5cdGlmICggdHltYXggPCB0bWF4IHx8IGlzTmFOKCB0bWF4ICkgKSB0bWF4ID0gdHltYXg7XG5cblx0aWYgKCBpbnZkaXJ6ID49IDAgKSB7XG5cblx0XHR0em1pbiA9ICggbWlueiAtIG96ICkgKiBpbnZkaXJ6O1xuXHRcdHR6bWF4ID0gKCBtYXh6IC0gb3ogKSAqIGludmRpcno7XG5cblx0fSBlbHNlIHtcblxuXHRcdHR6bWluID0gKCBtYXh6IC0gb3ogKSAqIGludmRpcno7XG5cdFx0dHptYXggPSAoIG1pbnogLSBveiApICogaW52ZGlyejtcblxuXHR9XG5cblx0aWYgKCAoIHRtaW4gPiB0em1heCApIHx8ICggdHptaW4gPiB0bWF4ICkgKSByZXR1cm4gZmFsc2U7XG5cblx0aWYgKCB0em1pbiA+IHRtaW4gfHwgdG1pbiAhPT0gdG1pbiApIHRtaW4gPSB0em1pbjtcblxuXHRpZiAoIHR6bWF4IDwgdG1heCB8fCB0bWF4ICE9PSB0bWF4ICkgdG1heCA9IHR6bWF4O1xuXG5cdC8vcmV0dXJuIHBvaW50IGNsb3Nlc3QgdG8gdGhlIHJheSAocG9zaXRpdmUgc2lkZSlcblxuXHRyZXR1cm4gdG1pbiA8PSBmYXIgJiYgdG1heCA+PSBuZWFyO1xuXG59XG4iLCAiaW1wb3J0IHsgaW50ZXJzZWN0VHJpIH0gZnJvbSAnLi4vLi4vdXRpbHMvVGhyZWVSYXlJbnRlcnNlY3RVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaXRlcmF0aW9uVXRpbHMudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RUcmlzX2luZGlyZWN0KCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIGludGVyc2VjdGlvbnMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGVuZCA9IG9mZnNldCArIGNvdW50OyBpIDwgZW5kOyBpICsrICkge1xuXG5cdFx0bGV0IHZpID0gX2luZGlyZWN0QnVmZmVyID8gX2luZGlyZWN0QnVmZmVyWyBpIF0gOiBpO1xuXHRcdGludGVyc2VjdFRyaSggZ2VvbWV0cnksIG1hdGVyaWFsT3JTaWRlLCByYXksIHZpLCBpbnRlcnNlY3Rpb25zLCBuZWFyLCBmYXIgKTtcblxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBpbnRlcnNlY3RDbG9zZXN0VHJpX2luZGlyZWN0KCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG9mZnNldCwgY291bnQsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGdlb21ldHJ5LCBfaW5kaXJlY3RCdWZmZXIgfSA9IGJ2aDtcblx0bGV0IGRpc3QgPSBJbmZpbml0eTtcblx0bGV0IHJlcyA9IG51bGw7XG5cdGZvciAoIGxldCBpID0gb2Zmc2V0LCBlbmQgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGVuZDsgaSArKyApIHtcblxuXHRcdGxldCBpbnRlcnNlY3Rpb247XG5cdFx0aW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0VHJpKCBnZW9tZXRyeSwgbWF0ZXJpYWxPclNpZGUsIHJheSwgX2luZGlyZWN0QnVmZmVyID8gX2luZGlyZWN0QnVmZmVyWyBpIF0gOiBpLCBudWxsLCBuZWFyLCBmYXIgKTtcblxuXG5cdFx0aWYgKCBpbnRlcnNlY3Rpb24gJiYgaW50ZXJzZWN0aW9uLmRpc3RhbmNlIDwgZGlzdCApIHtcblxuXHRcdFx0cmVzID0gaW50ZXJzZWN0aW9uO1xuXHRcdFx0ZGlzdCA9IGludGVyc2VjdGlvbi5kaXN0YW5jZTtcblxuXHRcdH1cblxuXHR9XG5cblx0cmV0dXJuIHJlcztcblxufVxuXG5mdW5jdGlvbiBpdGVyYXRlT3ZlclRyaWFuZ2xlc19pbmRpcmVjdChcblx0b2Zmc2V0LFxuXHRjb3VudCxcblx0YnZoLFxuXHRpbnRlcnNlY3RzVHJpYW5nbGVGdW5jLFxuXHRjb250YWluZWQsXG5cdGRlcHRoLFxuXHR0cmlhbmdsZVxuKSB7XG5cblx0Y29uc3QgeyBnZW9tZXRyeSB9ID0gYnZoO1xuXHRjb25zdCB7IGluZGV4IH0gPSBnZW9tZXRyeTtcblx0Y29uc3QgcG9zID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRsZXQgdHJpO1xuXHRcdHRyaSA9IGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApO1xuXG5cdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCB0cmkgKiAzLCBpbmRleCwgcG9zICk7XG5cdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0aWYgKCBpbnRlcnNlY3RzVHJpYW5nbGVGdW5jKCB0cmlhbmdsZSwgdHJpLCBjb250YWluZWQsIGRlcHRoICkgKSB7XG5cblx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0fVxuXG5cdH1cblxuXHRyZXR1cm4gZmFsc2U7XG5cbn1cblxuZXhwb3J0IHsgaW50ZXJzZWN0Q2xvc2VzdFRyaV9pbmRpcmVjdCwgaW50ZXJzZWN0VHJpc19pbmRpcmVjdCwgaXRlcmF0ZU92ZXJUcmlhbmdsZXNfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCB7IElTX0xFQUYsIE9GRlNFVCwgQ09VTlQsIExFRlRfTk9ERSwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IGludGVyc2VjdFRyaXMgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwicmF5Y2FzdC50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuZnVuY3Rpb24gcmF5Y2FzdCggYnZoLCByb290LCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpbnRlcnNlY3RzLCBuZWFyLCBmYXIgKSB7XG5cblx0QnVmZmVyU3RhY2suc2V0QnVmZmVyKCBidmguX3Jvb3RzWyByb290IF0gKTtcblx0aWYgKCBpbnRlcnNlY3RzTm9kZUJvdW5kcyggMCwgQnVmZmVyU3RhY2suZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0X3JheWNhc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cbn1cblxuZnVuY3Rpb24gX3JheWNhc3QoIG5vZGVJbmRleDMyLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApIHtcblxuXHRjb25zdCB7IGZsb2F0MzJBcnJheSwgdWludDE2QXJyYXksIHVpbnQzMkFycmF5IH0gPSBCdWZmZXJTdGFjaztcblx0Y29uc3Qgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cdGNvbnN0IGlzTGVhZiA9IElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdGNvbnN0IG9mZnNldCA9IE9GRlNFVCggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cdFx0Y29uc3QgY291bnQgPSBDT1VOVCggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cblxuXHRcdGludGVyc2VjdFRyaXMoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Y29uc3QgbGVmdEluZGV4ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIGxlZnRJbmRleCwgZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0XHRfcmF5Y2FzdCggbGVmdEluZGV4LCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcmlnaHRJbmRleCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIHJpZ2h0SW5kZXgsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdFx0X3JheWNhc3QoIHJpZ2h0SW5kZXgsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IHJheWNhc3QgfTtcbiIsICJpbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBTUExJVF9BWElTLCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmkgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0Rmlyc3QudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgX3h5ekZpZWxkcyA9IFsgJ3gnLCAneScsICd6JyBdO1xuXG5mdW5jdGlvbiByYXljYXN0Rmlyc3QoIGJ2aCwgcm9vdCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0bGV0IHJlc3VsdCA9IG51bGw7XG5cdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIDAsIEJ1ZmZlclN0YWNrLmZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdHJlc3VsdCA9IF9yYXljYXN0Rmlyc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdEZpcnN0KCBub2RlSW5kZXgzMiwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cblx0XHQvLyBlc2xpbnQtZGlzYWJsZS1uZXh0LWxpbmUgbm8tdW5yZWFjaGFibGVcblx0XHRyZXR1cm4gaW50ZXJzZWN0Q2xvc2VzdFRyaSggYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBvZmZzZXQsIGNvdW50LCBuZWFyLCBmYXIgKTtcblxuXG5cdH0gZWxzZSB7XG5cblx0XHQvLyBjb25zaWRlciB0aGUgcG9zaXRpb24gb2YgdGhlIHNwbGl0IHBsYW5lIHdpdGggcmVzcGVjdCB0byB0aGUgb25jb21pbmcgcmF5OyB3aGljaGV2ZXIgZGlyZWN0aW9uXG5cdFx0Ly8gdGhlIHJheSBpcyBjb21pbmcgZnJvbSwgbG9vayBmb3IgYW4gaW50ZXJzZWN0aW9uIGFtb25nIHRoYXQgc2lkZSBvZiB0aGUgdHJlZSBmaXJzdFxuXHRcdGNvbnN0IHNwbGl0QXhpcyA9IFNQTElUX0FYSVMoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IHh5ekF4aXMgPSBfeHl6RmllbGRzWyBzcGxpdEF4aXMgXTtcblx0XHRjb25zdCByYXlEaXIgPSByYXkuZGlyZWN0aW9uWyB4eXpBeGlzIF07XG5cdFx0Y29uc3QgbGVmdFRvUmlnaHQgPSByYXlEaXIgPj0gMDtcblxuXHRcdC8vIGMxIGlzIHRoZSBjaGlsZCB0byBjaGVjayBmaXJzdFxuXHRcdGxldCBjMSwgYzI7XG5cdFx0aWYgKCBsZWZ0VG9SaWdodCApIHtcblxuXHRcdFx0YzEgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0XHRjMiA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0YzEgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdGMyID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgYzFJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzTm9kZUJvdW5kcyggYzEsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKTtcblx0XHRjb25zdCBjMVJlc3VsdCA9IGMxSW50ZXJzZWN0aW9uID8gX3JheWNhc3RGaXJzdCggYzEsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkgOiBudWxsO1xuXG5cdFx0Ly8gaWYgd2UgZ290IGFuIGludGVyc2VjdGlvbiBpbiB0aGUgZmlyc3Qgbm9kZSBhbmQgaXQncyBjbG9zZXIgdGhhbiB0aGUgc2Vjb25kIG5vZGUncyBib3VuZGluZ1xuXHRcdC8vIGJveCwgd2UgZG9uJ3QgbmVlZCB0byBjb25zaWRlciB0aGUgc2Vjb25kIG5vZGUgYmVjYXVzZSBpdCBjb3VsZG4ndCBwb3NzaWJseSBiZSBhIGJldHRlciByZXN1bHRcblx0XHRpZiAoIGMxUmVzdWx0ICkge1xuXG5cdFx0XHQvLyBjaGVjayBpZiB0aGUgcG9pbnQgaXMgd2l0aGluIHRoZSBzZWNvbmQgYm91bmRzXG5cdFx0XHQvLyBcInBvaW50XCIgaXMgaW4gdGhlIGxvY2FsIGZyYW1lIG9mIHRoZSBidmhcblx0XHRcdGNvbnN0IHBvaW50ID0gYzFSZXN1bHQucG9pbnRbIHh5ekF4aXMgXTtcblx0XHRcdGNvbnN0IGlzT3V0c2lkZSA9IGxlZnRUb1JpZ2h0ID9cblx0XHRcdFx0cG9pbnQgPD0gZmxvYXQzMkFycmF5WyBjMiArIHNwbGl0QXhpcyBdIDogLy8gbWluIGJvdW5kaW5nIGRhdGFcblx0XHRcdFx0cG9pbnQgPj0gZmxvYXQzMkFycmF5WyBjMiArIHNwbGl0QXhpcyArIDMgXTsgLy8gbWF4IGJvdW5kaW5nIGRhdGFcblxuXHRcdFx0aWYgKCBpc091dHNpZGUgKSB7XG5cblx0XHRcdFx0cmV0dXJuIGMxUmVzdWx0O1xuXG5cdFx0XHR9XG5cblx0XHR9XG5cblx0XHQvLyBlaXRoZXIgdGhlcmUgd2FzIG5vIGludGVyc2VjdGlvbiBpbiB0aGUgZmlyc3Qgbm9kZSwgb3IgdGhlcmUgY291bGQgc3RpbGwgYmUgYSBjbG9zZXJcblx0XHQvLyBpbnRlcnNlY3Rpb24gaW4gdGhlIHNlY29uZCwgc28gY2hlY2sgdGhlIHNlY29uZCBub2RlIGFuZCB0aGVuIHRha2UgdGhlIGJldHRlciBvZiB0aGUgdHdvXG5cdFx0Y29uc3QgYzJJbnRlcnNlY3Rpb24gPSBpbnRlcnNlY3RzTm9kZUJvdW5kcyggYzIsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKTtcblx0XHRjb25zdCBjMlJlc3VsdCA9IGMySW50ZXJzZWN0aW9uID8gX3JheWNhc3RGaXJzdCggYzIsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkgOiBudWxsO1xuXG5cdFx0aWYgKCBjMVJlc3VsdCAmJiBjMlJlc3VsdCApIHtcblxuXHRcdFx0cmV0dXJuIGMxUmVzdWx0LmRpc3RhbmNlIDw9IGMyUmVzdWx0LmRpc3RhbmNlID8gYzFSZXN1bHQgOiBjMlJlc3VsdDtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdHJldHVybiBjMVJlc3VsdCB8fCBjMlJlc3VsdCB8fCBudWxsO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByYXljYXN0Rmlyc3QgfTtcbiIsICJpbXBvcnQgeyBCb3gzLCBNYXRyaXg0IH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgT3JpZW50ZWRCb3ggfSBmcm9tICcuLi8uLi9tYXRoL09yaWVudGVkQm94LmpzJztcbmltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGUgfSBmcm9tICcuLi8uLi9tYXRoL0V4dGVuZGVkVHJpYW5nbGUuanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBhcnJheVRvQm94IH0gZnJvbSAnLi4vLi4vdXRpbHMvQXJyYXlCb3hVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgQk9VTkRJTkdfREFUQV9JTkRFWCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcbmltcG9ydCB7IEJ1ZmZlclN0YWNrIH0gZnJvbSAnLi4vdXRpbHMvQnVmZmVyU3RhY2suanMnO1xuaW1wb3J0IHsgZ2V0VHJpQ291bnQgfSBmcm9tICcuLi9idWlsZC9nZW9tZXRyeVV0aWxzLmpzJztcblxuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiaW50ZXJzZWN0c0dlb21ldHJ5LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBlc2xpbnQtZGlzYWJsZSBpbmRlbnQgKi9cblxuY29uc3QgYm91bmRpbmdCb3ggPSAvKiBAX19QVVJFX18gKi8gbmV3IEJveDMoKTtcbmNvbnN0IHRyaWFuZ2xlID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCk7XG5jb25zdCB0cmlhbmdsZTIgPSAvKiBAX19QVVJFX18gKi8gbmV3IEV4dGVuZGVkVHJpYW5nbGUoKTtcbmNvbnN0IGludmVydGVkTWF0ID0gLyogQF9fUFVSRV9fICovIG5ldyBNYXRyaXg0KCk7XG5cbmNvbnN0IG9iYiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgT3JpZW50ZWRCb3goKTtcbmNvbnN0IG9iYjIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5cbmZ1bmN0aW9uIGludGVyc2VjdHNHZW9tZXRyeSggYnZoLCByb290LCBvdGhlckdlb21ldHJ5LCBnZW9tZXRyeVRvQnZoICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cdGNvbnN0IHJlc3VsdCA9IF9pbnRlcnNlY3RzR2VvbWV0cnkoIDAsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCApO1xuXHRCdWZmZXJTdGFjay5jbGVhckJ1ZmZlcigpO1xuXG5cdHJldHVybiByZXN1bHQ7XG5cbn1cblxuZnVuY3Rpb24gX2ludGVyc2VjdHNHZW9tZXRyeSggbm9kZUluZGV4MzIsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiID0gbnVsbCApIHtcblxuXHRjb25zdCB7IGZsb2F0MzJBcnJheSwgdWludDE2QXJyYXksIHVpbnQzMkFycmF5IH0gPSBCdWZmZXJTdGFjaztcblx0bGV0IG5vZGVJbmRleDE2ID0gbm9kZUluZGV4MzIgKiAyO1xuXG5cdGlmICggY2FjaGVkT2JiID09PSBudWxsICkge1xuXG5cdFx0aWYgKCAhIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3ggKSB7XG5cblx0XHRcdG90aGVyR2VvbWV0cnkuY29tcHV0ZUJvdW5kaW5nQm94KCk7XG5cblx0XHR9XG5cblx0XHRvYmIuc2V0KCBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94Lm1pbiwgb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5tYXgsIGdlb21ldHJ5VG9CdmggKTtcblx0XHRjYWNoZWRPYmIgPSBvYmI7XG5cblx0fVxuXG5cdGNvbnN0IGlzTGVhZiA9IElTX0xFQUYoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXHRpZiAoIGlzTGVhZiApIHtcblxuXHRcdGNvbnN0IHRoaXNHZW9tZXRyeSA9IGJ2aC5nZW9tZXRyeTtcblx0XHRjb25zdCB0aGlzSW5kZXggPSB0aGlzR2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3QgdGhpc1BvcyA9IHRoaXNHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdFx0Y29uc3Qgb3RoZXJJbmRleCA9IG90aGVyR2VvbWV0cnkuaW5kZXg7XG5cdFx0Y29uc3Qgb3RoZXJQb3MgPSBvdGhlckdlb21ldHJ5LmF0dHJpYnV0ZXMucG9zaXRpb247XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0Ly8gZ2V0IHRoZSBpbnZlcnNlIG9mIHRoZSBnZW9tZXRyeSBtYXRyaXggc28gd2UgY2FuIHRyYW5zZm9ybSBvdXIgdHJpYW5nbGVzIGludG8gdGhlXG5cdFx0Ly8gZ2VvbWV0cnkgc3BhY2Ugd2UncmUgdHJ5aW5nIHRvIHRlc3QuIFdlIGFzc3VtZSB0aGVyZSBhcmUgZmV3ZXIgdHJpYW5nbGVzIGJlaW5nIGNoZWNrZWRcblx0XHQvLyBoZXJlLlxuXHRcdGludmVydGVkTWF0LmNvcHkoIGdlb21ldHJ5VG9CdmggKS5pbnZlcnQoKTtcblxuXHRcdGlmICggb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlICkge1xuXG5cdFx0XHQvLyBpZiB0aGVyZSdzIGEgYm91bmRzIHRyZWVcblx0XHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIG5vZGVJbmRleDMyICksIGZsb2F0MzJBcnJheSwgb2JiMiApO1xuXHRcdFx0b2JiMi5tYXRyaXguY29weSggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdG9iYjIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHQvLyBUT0RPOiB1c2UgYSB0cmlhbmdsZSBpdGVyYXRpb24gZnVuY3Rpb24gaGVyZVxuXHRcdFx0Y29uc3QgcmVzID0gb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlLnNoYXBlY2FzdCgge1xuXG5cdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6IGJveCA9PiBvYmIyLmludGVyc2VjdHNCb3goIGJveCApLFxuXG5cdFx0XHRcdGludGVyc2VjdHNUcmlhbmdsZTogdHJpID0+IHtcblxuXHRcdFx0XHRcdHRyaS5hLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5iLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdHRyaS5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblxuXHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0ICogMywgbCA9ICggY291bnQgKyBvZmZzZXQgKSAqIDM7IGkgPCBsOyBpICs9IDMgKSB7XG5cblx0XHRcdFx0XHRcdC8vIHRoaXMgdHJpYW5nbGUgbmVlZHMgdG8gYmUgdHJhbnNmb3JtZWQgaW50byB0aGUgY3VycmVudCBCVkggY29vcmRpbmF0ZSBmcmFtZVxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgaSwgdGhpc0luZGV4LCB0aGlzUG9zICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXHRcdFx0XHRcdFx0aWYgKCB0cmkuaW50ZXJzZWN0c1RyaWFuZ2xlKCB0cmlhbmdsZTIgKSApIHtcblxuXHRcdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0fVxuXG5cblx0XHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9ICk7XG5cblx0XHRcdHJldHVybiByZXM7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHQvLyBpZiB3ZSdyZSBqdXN0IGRlYWxpbmcgd2l0aCByYXcgZ2VvbWV0cnlcblx0XHRcdGNvbnN0IG90aGVyVHJpYW5nbGVDb3VudCA9IGdldFRyaUNvdW50KCBvdGhlckdlb21ldHJ5ICk7XG5cblxuXHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQgKiAzLCBsID0gKCBjb3VudCArIG9mZnNldCApICogMzsgaSA8IGw7IGkgKz0gMyApIHtcblxuXHRcdFx0XHQvLyB0aGlzIHRyaWFuZ2xlIG5lZWRzIHRvIGJlIHRyYW5zZm9ybWVkIGludG8gdGhlIGN1cnJlbnQgQlZIIGNvb3JkaW5hdGUgZnJhbWVcblx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCBpLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblxuXG5cdFx0XHRcdHRyaWFuZ2xlLmEuYXBwbHlNYXRyaXg0KCBpbnZlcnRlZE1hdCApO1xuXHRcdFx0XHR0cmlhbmdsZS5iLmFwcGx5TWF0cml4NCggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdFx0dHJpYW5nbGUuYy5hcHBseU1hdHJpeDQoIGludmVydGVkTWF0ICk7XG5cdFx0XHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IG90aGVyVHJpYW5nbGVDb3VudCAqIDM7IGkyIDwgbDI7IGkyICs9IDMgKSB7XG5cblx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiwgb3RoZXJJbmRleCwgb3RoZXJQb3MgKTtcblx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0aWYgKCB0cmlhbmdsZS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblxuXHRcdFx0fVxuXG5cblx0XHR9XG5cblx0fSBlbHNlIHtcblxuXHRcdGNvbnN0IGxlZnQgPSBMRUZUX05PREUoIG5vZGVJbmRleDMyICk7XG5cdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIGxlZnQgKSwgZmxvYXQzMkFycmF5LCBib3VuZGluZ0JveCApO1xuXHRcdGNvbnN0IGxlZnRJbnRlcnNlY3Rpb24gPVxuXHRcdFx0Y2FjaGVkT2JiLmludGVyc2VjdHNCb3goIGJvdW5kaW5nQm94ICkgJiZcblx0XHRcdF9pbnRlcnNlY3RzR2VvbWV0cnkoIGxlZnQsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiICk7XG5cblx0XHRpZiAoIGxlZnRJbnRlcnNlY3Rpb24gKSByZXR1cm4gdHJ1ZTtcblxuXHRcdGFycmF5VG9Cb3goIEJPVU5ESU5HX0RBVEFfSU5ERVgoIHJpZ2h0ICksIGZsb2F0MzJBcnJheSwgYm91bmRpbmdCb3ggKTtcblx0XHRjb25zdCByaWdodEludGVyc2VjdGlvbiA9XG5cdFx0XHRjYWNoZWRPYmIuaW50ZXJzZWN0c0JveCggYm91bmRpbmdCb3ggKSAmJlxuXHRcdFx0X2ludGVyc2VjdHNHZW9tZXRyeSggcmlnaHQsIGJ2aCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCwgY2FjaGVkT2JiICk7XG5cblx0XHRpZiAoIHJpZ2h0SW50ZXJzZWN0aW9uICkgcmV0dXJuIHRydWU7XG5cblx0XHRyZXR1cm4gZmFsc2U7XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IGludGVyc2VjdHNHZW9tZXRyeSB9O1xuIiwgImltcG9ydCB7IE1hdHJpeDQsIFZlY3RvcjMgfSBmcm9tICd0aHJlZSc7XG5pbXBvcnQgeyBPcmllbnRlZEJveCB9IGZyb20gJy4uLy4uL21hdGgvT3JpZW50ZWRCb3guanMnO1xuaW1wb3J0IHsgc2V0VHJpYW5nbGUgfSBmcm9tICcuLi8uLi91dGlscy9UcmlhbmdsZVV0aWxpdGllcy5qcyc7XG5pbXBvcnQgeyBnZXRUcmlDb3VudCB9IGZyb20gJy4uL2J1aWxkL2dlb21ldHJ5VXRpbHMuanMnO1xuaW1wb3J0IHsgRXh0ZW5kZWRUcmlhbmdsZVBvb2wgfSBmcm9tICcuLi8uLi91dGlscy9FeHRlbmRlZFRyaWFuZ2xlUG9vbC5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJjbG9zZXN0UG9pbnRUb0dlb21ldHJ5LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5jb25zdCB0ZW1wTWF0cml4ID0gLyogQF9fUFVSRV9fICovIG5ldyBNYXRyaXg0KCk7XG5jb25zdCBvYmIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5jb25zdCBvYmIyID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3QgdGVtcDEgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXAyID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMyA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcDQgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcblxuZnVuY3Rpb24gY2xvc2VzdFBvaW50VG9HZW9tZXRyeShcblx0YnZoLFxuXHRvdGhlckdlb21ldHJ5LFxuXHRnZW9tZXRyeVRvQnZoLFxuXHR0YXJnZXQxID0geyB9LFxuXHR0YXJnZXQyID0geyB9LFxuXHRtaW5UaHJlc2hvbGQgPSAwLFxuXHRtYXhUaHJlc2hvbGQgPSBJbmZpbml0eSxcbikge1xuXG5cdGlmICggISBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94ICkge1xuXG5cdFx0b3RoZXJHZW9tZXRyeS5jb21wdXRlQm91bmRpbmdCb3goKTtcblxuXHR9XG5cblx0b2JiLnNldCggb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5taW4sIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWF4LCBnZW9tZXRyeVRvQnZoICk7XG5cdG9iYi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0Y29uc3QgZ2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdGNvbnN0IHBvcyA9IGdlb21ldHJ5LmF0dHJpYnV0ZXMucG9zaXRpb247XG5cdGNvbnN0IGluZGV4ID0gZ2VvbWV0cnkuaW5kZXg7XG5cdGNvbnN0IG90aGVyUG9zID0gb3RoZXJHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRjb25zdCBvdGhlckluZGV4ID0gb3RoZXJHZW9tZXRyeS5pbmRleDtcblx0Y29uc3QgdHJpYW5nbGUgPSBFeHRlbmRlZFRyaWFuZ2xlUG9vbC5nZXRQcmltaXRpdmUoKTtcblx0Y29uc3QgdHJpYW5nbGUyID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cblx0bGV0IHRlbXBUYXJnZXQxID0gdGVtcDE7XG5cdGxldCB0ZW1wVGFyZ2V0RGVzdDEgPSB0ZW1wMjtcblx0bGV0IHRlbXBUYXJnZXQyID0gbnVsbDtcblx0bGV0IHRlbXBUYXJnZXREZXN0MiA9IG51bGw7XG5cblx0aWYgKCB0YXJnZXQyICkge1xuXG5cdFx0dGVtcFRhcmdldDIgPSB0ZW1wMztcblx0XHR0ZW1wVGFyZ2V0RGVzdDIgPSB0ZW1wNDtcblxuXHR9XG5cblx0bGV0IGNsb3Nlc3REaXN0YW5jZSA9IEluZmluaXR5O1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlVHJpSW5kZXggPSBudWxsO1xuXHRsZXQgY2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IG51bGw7XG5cdHRlbXBNYXRyaXguY29weSggZ2VvbWV0cnlUb0J2aCApLmludmVydCgpO1xuXHRvYmIyLm1hdHJpeC5jb3B5KCB0ZW1wTWF0cml4ICk7XG5cdGJ2aC5zaGFwZWNhc3QoXG5cdFx0e1xuXG5cdFx0XHRib3VuZHNUcmF2ZXJzZU9yZGVyOiBib3ggPT4ge1xuXG5cdFx0XHRcdHJldHVybiBvYmIuZGlzdGFuY2VUb0JveCggYm94ICk7XG5cblx0XHRcdH0sXG5cblx0XHRcdGludGVyc2VjdHNCb3VuZHM6ICggYm94LCBpc0xlYWYsIHNjb3JlICkgPT4ge1xuXG5cdFx0XHRcdGlmICggc2NvcmUgPCBjbG9zZXN0RGlzdGFuY2UgJiYgc2NvcmUgPCBtYXhUaHJlc2hvbGQgKSB7XG5cblx0XHRcdFx0XHQvLyBpZiB3ZSBrbm93IHRoZSB0cmlhbmdsZXMgb2YgdGhpcyBib3VuZHMgd2lsbCBiZSBpbnRlcnNlY3RlZCBuZXh0IHRoZW5cblx0XHRcdFx0XHQvLyBzYXZlIHRoZSBib3VuZHMgdG8gdXNlIGR1cmluZyB0cmlhbmdsZSBjaGVja3MuXG5cdFx0XHRcdFx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRcdFx0XHRcdG9iYjIubWluLmNvcHkoIGJveC5taW4gKTtcblx0XHRcdFx0XHRcdG9iYjIubWF4LmNvcHkoIGJveC5tYXggKTtcblx0XHRcdFx0XHRcdG9iYjIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0fSxcblxuXHRcdFx0aW50ZXJzZWN0c1JhbmdlOiAoIG9mZnNldCwgY291bnQgKSA9PiB7XG5cblx0XHRcdFx0aWYgKCBvdGhlckdlb21ldHJ5LmJvdW5kc1RyZWUgKSB7XG5cblx0XHRcdFx0XHQvLyBpZiB0aGUgb3RoZXIgZ2VvbWV0cnkgaGFzIGEgYnZoIHRoZW4gdXNlIHRoZSBhY2NlbGVyYXRlZCBwYXRoIHdoZXJlIHdlIHVzZSBzaGFwZWNhc3QgdG8gZmluZFxuXHRcdFx0XHRcdC8vIHRoZSBjbG9zZXN0IGJvdW5kcyBpbiB0aGUgb3RoZXIgZ2VvbWV0cnkgdG8gY2hlY2suXG5cdFx0XHRcdFx0Y29uc3Qgb3RoZXJCdmggPSBvdGhlckdlb21ldHJ5LmJvdW5kc1RyZWU7XG5cdFx0XHRcdFx0cmV0dXJuIG90aGVyQnZoLnNoYXBlY2FzdCgge1xuXHRcdFx0XHRcdFx0Ym91bmRzVHJhdmVyc2VPcmRlcjogYm94ID0+IHtcblxuXHRcdFx0XHRcdFx0XHRyZXR1cm4gb2JiMi5kaXN0YW5jZVRvQm94KCBib3ggKTtcblxuXHRcdFx0XHRcdFx0fSxcblxuXHRcdFx0XHRcdFx0aW50ZXJzZWN0c0JvdW5kczogKCBib3gsIGlzTGVhZiwgc2NvcmUgKSA9PiB7XG5cblx0XHRcdFx0XHRcdFx0cmV0dXJuIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlICYmIHNjb3JlIDwgbWF4VGhyZXNob2xkO1xuXG5cdFx0XHRcdFx0XHR9LFxuXG5cdFx0XHRcdFx0XHRpbnRlcnNlY3RzUmFuZ2U6ICggb3RoZXJPZmZzZXQsIG90aGVyQ291bnQgKSA9PiB7XG5cblx0XHRcdFx0XHRcdFx0Zm9yICggbGV0IGkyID0gb3RoZXJPZmZzZXQsIGwyID0gb3RoZXJPZmZzZXQgKyBvdGhlckNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXG5cdFx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cblx0XHRcdFx0XHRcdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgMyAqIGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCBkaXN0ID0gdHJpYW5nbGUuZGlzdGFuY2VUb1RyaWFuZ2xlKCB0cmlhbmdsZTIsIHRlbXBUYXJnZXQxLCB0ZW1wVGFyZ2V0MiApO1xuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGlmICggdGVtcFRhcmdldERlc3QyICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZSA9IGRpc3Q7XG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9LFxuXHRcdFx0XHRcdH0gKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Ly8gSWYgbm8gYm91bmRzIHRyZWUgdGhlbiB3ZSdsbCBqdXN0IGNoZWNrIGV2ZXJ5IHRyaWFuZ2xlLlxuXHRcdFx0XHRcdGNvbnN0IHRyaUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblx0XHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IHRyaUNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblxuXHRcdFx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUsIDMgKiBpLCBpbmRleCwgcG9zICk7XG5cblx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdGNvbnN0IGRpc3QgPSB0cmlhbmdsZS5kaXN0YW5jZVRvVHJpYW5nbGUoIHRyaWFuZ2xlMiwgdGVtcFRhcmdldDEsIHRlbXBUYXJnZXQyICk7XG5cdFx0XHRcdFx0XHRcdGlmICggZGlzdCA8IGNsb3Nlc3REaXN0YW5jZSApIHtcblxuXHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0aWYgKCB0ZW1wVGFyZ2V0RGVzdDIgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0Mi5jb3B5KCB0ZW1wVGFyZ2V0MiApO1xuXG5cdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlID0gZGlzdDtcblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VUcmlJbmRleCA9IGk7XG5cdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdFx0XHQvLyBzdG9wIHRyYXZlcnNhbCBpZiB3ZSBmaW5kIGEgcG9pbnQgdGhhdCdzIHVuZGVyIHRoZSBnaXZlbiB0aHJlc2hvbGRcblx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9LFxuXG5cdFx0fVxuXG5cdCk7XG5cblx0RXh0ZW5kZWRUcmlhbmdsZVBvb2wucmVsZWFzZVByaW1pdGl2ZSggdHJpYW5nbGUgKTtcblx0RXh0ZW5kZWRUcmlhbmdsZVBvb2wucmVsZWFzZVByaW1pdGl2ZSggdHJpYW5nbGUyICk7XG5cblx0aWYgKCBjbG9zZXN0RGlzdGFuY2UgPT09IEluZmluaXR5ICkge1xuXG5cdFx0cmV0dXJuIG51bGw7XG5cblx0fVxuXG5cdGlmICggISB0YXJnZXQxLnBvaW50ICkge1xuXG5cdFx0dGFyZ2V0MS5wb2ludCA9IHRlbXBUYXJnZXREZXN0MS5jbG9uZSgpO1xuXG5cdH0gZWxzZSB7XG5cblx0XHR0YXJnZXQxLnBvaW50LmNvcHkoIHRlbXBUYXJnZXREZXN0MSApO1xuXG5cdH1cblxuXHR0YXJnZXQxLmRpc3RhbmNlID0gY2xvc2VzdERpc3RhbmNlLFxuXHR0YXJnZXQxLmZhY2VJbmRleCA9IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4O1xuXG5cdGlmICggdGFyZ2V0MiApIHtcblxuXHRcdGlmICggISB0YXJnZXQyLnBvaW50ICkgdGFyZ2V0Mi5wb2ludCA9IHRlbXBUYXJnZXREZXN0Mi5jbG9uZSgpO1xuXHRcdGVsc2UgdGFyZ2V0Mi5wb2ludC5jb3B5KCB0ZW1wVGFyZ2V0RGVzdDIgKTtcblx0XHR0YXJnZXQyLnBvaW50LmFwcGx5TWF0cml4NCggdGVtcE1hdHJpeCApO1xuXHRcdHRlbXBUYXJnZXREZXN0MS5hcHBseU1hdHJpeDQoIHRlbXBNYXRyaXggKTtcblx0XHR0YXJnZXQyLmRpc3RhbmNlID0gdGVtcFRhcmdldERlc3QxLnN1YiggdGFyZ2V0Mi5wb2ludCApLmxlbmd0aCgpO1xuXHRcdHRhcmdldDIuZmFjZUluZGV4ID0gY2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleDtcblxuXHR9XG5cblx0cmV0dXJuIHRhcmdldDE7XG5cbn1cblxuZXhwb3J0IHsgY2xvc2VzdFBvaW50VG9HZW9tZXRyeSB9O1xuIiwgImltcG9ydCB7IFVJTlQzMl9QRVJfTk9ERSwgQllURVNfUEVSX05PREUgfSBmcm9tICcuLi9Db25zdGFudHMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcblxuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyZWZpdC50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG5cbmZ1bmN0aW9uIHJlZml0X2luZGlyZWN0KCBidmgsIG5vZGVJbmRpY2VzID0gbnVsbCApIHtcblxuXHRpZiAoIG5vZGVJbmRpY2VzICYmIEFycmF5LmlzQXJyYXkoIG5vZGVJbmRpY2VzICkgKSB7XG5cblx0XHRub2RlSW5kaWNlcyA9IG5ldyBTZXQoIG5vZGVJbmRpY2VzICk7XG5cblx0fVxuXG5cdGNvbnN0IGdlb21ldHJ5ID0gYnZoLmdlb21ldHJ5O1xuXHRjb25zdCBpbmRleEFyciA9IGdlb21ldHJ5LmluZGV4ID8gZ2VvbWV0cnkuaW5kZXguYXJyYXkgOiBudWxsO1xuXHRjb25zdCBwb3NBdHRyID0gZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblxuXHRsZXQgYnVmZmVyLCB1aW50MzJBcnJheSwgdWludDE2QXJyYXksIGZsb2F0MzJBcnJheTtcblx0bGV0IGJ5dGVPZmZzZXQgPSAwO1xuXHRjb25zdCByb290cyA9IGJ2aC5fcm9vdHM7XG5cdGZvciAoIGxldCBpID0gMCwgbCA9IHJvb3RzLmxlbmd0aDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRidWZmZXIgPSByb290c1sgaSBdO1xuXHRcdHVpbnQzMkFycmF5ID0gbmV3IFVpbnQzMkFycmF5KCBidWZmZXIgKTtcblx0XHR1aW50MTZBcnJheSA9IG5ldyBVaW50MTZBcnJheSggYnVmZmVyICk7XG5cdFx0ZmxvYXQzMkFycmF5ID0gbmV3IEZsb2F0MzJBcnJheSggYnVmZmVyICk7XG5cblx0XHRfdHJhdmVyc2UoIDAsIGJ5dGVPZmZzZXQgKTtcblx0XHRieXRlT2Zmc2V0ICs9IGJ1ZmZlci5ieXRlTGVuZ3RoO1xuXG5cdH1cblxuXHRmdW5jdGlvbiBfdHJhdmVyc2UoIG5vZGVJbmRleDMyLCBieXRlT2Zmc2V0LCBmb3JjZSA9IGZhbHNlICkge1xuXG5cdFx0Y29uc3Qgbm9kZUluZGV4MTYgPSBub2RlSW5kZXgzMiAqIDI7XG5cdFx0aWYgKCBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKSApIHtcblxuXHRcdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0XHRsZXQgbWlueCA9IEluZmluaXR5O1xuXHRcdFx0bGV0IG1pbnkgPSBJbmZpbml0eTtcblx0XHRcdGxldCBtaW56ID0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eCA9IC0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eSA9IC0gSW5maW5pdHk7XG5cdFx0XHRsZXQgbWF4eiA9IC0gSW5maW5pdHk7XG5cblx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IHQgPSAzICogYnZoLnJlc29sdmVUcmlhbmdsZUluZGV4KCBpICk7XG5cdFx0XHRcdGZvciAoIGxldCBqID0gMDsgaiA8IDM7IGogKysgKSB7XG5cblx0XHRcdFx0XHRsZXQgaW5kZXggPSB0ICsgajtcblx0XHRcdFx0XHRpbmRleCA9IGluZGV4QXJyID8gaW5kZXhBcnJbIGluZGV4IF0gOiBpbmRleDtcblxuXHRcdFx0XHRcdGNvbnN0IHggPSBwb3NBdHRyLmdldFgoIGluZGV4ICk7XG5cdFx0XHRcdFx0Y29uc3QgeSA9IHBvc0F0dHIuZ2V0WSggaW5kZXggKTtcblx0XHRcdFx0XHRjb25zdCB6ID0gcG9zQXR0ci5nZXRaKCBpbmRleCApO1xuXG5cdFx0XHRcdFx0aWYgKCB4IDwgbWlueCApIG1pbnggPSB4O1xuXHRcdFx0XHRcdGlmICggeCA+IG1heHggKSBtYXh4ID0geDtcblxuXHRcdFx0XHRcdGlmICggeSA8IG1pbnkgKSBtaW55ID0geTtcblx0XHRcdFx0XHRpZiAoIHkgPiBtYXh5ICkgbWF4eSA9IHk7XG5cblx0XHRcdFx0XHRpZiAoIHogPCBtaW56ICkgbWlueiA9IHo7XG5cdFx0XHRcdFx0aWYgKCB6ID4gbWF4eiApIG1heHogPSB6O1xuXG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9XG5cblxuXHRcdFx0aWYgKFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdICE9PSBtaW54IHx8XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAxIF0gIT09IG1pbnkgfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDIgXSAhPT0gbWlueiB8fFxuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gIT09IG1heHggfHxcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDQgXSAhPT0gbWF4eSB8fFxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNSBdICE9PSBtYXh6XG5cdFx0XHQpIHtcblxuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgMCBdID0gbWlueDtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDEgXSA9IG1pbnk7XG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAyIF0gPSBtaW56O1xuXG5cdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyAzIF0gPSBtYXh4O1xuXHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgNCBdID0gbWF4eTtcblx0XHRcdFx0ZmxvYXQzMkFycmF5WyBub2RlSW5kZXgzMiArIDUgXSA9IG1heHo7XG5cblx0XHRcdFx0cmV0dXJuIHRydWU7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0cmV0dXJuIGZhbHNlO1xuXG5cdFx0XHR9XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0Y29uc3QgcmlnaHQgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdFx0Ly8gdGhlIGlkZW50aWZ5aW5nIG5vZGUgaW5kaWNlcyBwcm92aWRlZCBieSB0aGUgc2hhcGVjYXN0IGZ1bmN0aW9uIGluY2x1ZGUgb2Zmc2V0cyBvZiBhbGxcblx0XHRcdC8vIHJvb3QgYnVmZmVycyB0byBndWFyYW50ZWUgdGhleSdyZSB1bmlxdWUgYmV0d2VlbiByb290cyBzbyBvZmZzZXQgbGVmdCBhbmQgcmlnaHQgaW5kaWNlcyBoZXJlLlxuXHRcdFx0bGV0IGZvcmNlQ2hpbGRyZW4gPSBmb3JjZTtcblx0XHRcdGxldCBpbmNsdWRlc0xlZnQgPSBmYWxzZTtcblx0XHRcdGxldCBpbmNsdWRlc1JpZ2h0ID0gZmFsc2U7XG5cblx0XHRcdGlmICggbm9kZUluZGljZXMgKSB7XG5cblx0XHRcdFx0Ly8gaWYgd2Ugc2VlIHRoYXQgbmVpdGhlciB0aGUgbGVmdCBvciByaWdodCBjaGlsZCBhcmUgaW5jbHVkZWQgaW4gdGhlIHNldCB0aGF0IG5lZWQgdG8gYmUgdXBkYXRlZFxuXHRcdFx0XHQvLyB0aGVuIHdlIGFzc3VtZSB0aGF0IGFsbCBjaGlsZHJlbiBuZWVkIHRvIGJlIHVwZGF0ZWQuXG5cdFx0XHRcdGlmICggISBmb3JjZUNoaWxkcmVuICkge1xuXG5cdFx0XHRcdFx0Y29uc3QgbGVmdE5vZGVJZCA9IGxlZnQgLyBVSU5UMzJfUEVSX05PREUgKyBieXRlT2Zmc2V0IC8gQllURVNfUEVSX05PREU7XG5cdFx0XHRcdFx0Y29uc3QgcmlnaHROb2RlSWQgPSByaWdodCAvIFVJTlQzMl9QRVJfTk9ERSArIGJ5dGVPZmZzZXQgLyBCWVRFU19QRVJfTk9ERTtcblx0XHRcdFx0XHRpbmNsdWRlc0xlZnQgPSBub2RlSW5kaWNlcy5oYXMoIGxlZnROb2RlSWQgKTtcblx0XHRcdFx0XHRpbmNsdWRlc1JpZ2h0ID0gbm9kZUluZGljZXMuaGFzKCByaWdodE5vZGVJZCApO1xuXHRcdFx0XHRcdGZvcmNlQ2hpbGRyZW4gPSAhIGluY2x1ZGVzTGVmdCAmJiAhIGluY2x1ZGVzUmlnaHQ7XG5cblx0XHRcdFx0fVxuXG5cdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdGluY2x1ZGVzTGVmdCA9IHRydWU7XG5cdFx0XHRcdGluY2x1ZGVzUmlnaHQgPSB0cnVlO1xuXG5cdFx0XHR9XG5cblx0XHRcdGNvbnN0IHRyYXZlcnNlTGVmdCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNMZWZ0O1xuXHRcdFx0Y29uc3QgdHJhdmVyc2VSaWdodCA9IGZvcmNlQ2hpbGRyZW4gfHwgaW5jbHVkZXNSaWdodDtcblxuXHRcdFx0bGV0IGxlZnRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VMZWZ0ICkge1xuXG5cdFx0XHRcdGxlZnRDaGFuZ2UgPSBfdHJhdmVyc2UoIGxlZnQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRsZXQgcmlnaHRDaGFuZ2UgPSBmYWxzZTtcblx0XHRcdGlmICggdHJhdmVyc2VSaWdodCApIHtcblxuXHRcdFx0XHRyaWdodENoYW5nZSA9IF90cmF2ZXJzZSggcmlnaHQsIGJ5dGVPZmZzZXQsIGZvcmNlQ2hpbGRyZW4gKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRjb25zdCBkaWRDaGFuZ2UgPSBsZWZ0Q2hhbmdlIHx8IHJpZ2h0Q2hhbmdlO1xuXHRcdFx0aWYgKCBkaWRDaGFuZ2UgKSB7XG5cblx0XHRcdFx0Zm9yICggbGV0IGkgPSAwOyBpIDwgMzsgaSArKyApIHtcblxuXHRcdFx0XHRcdGNvbnN0IGxlZnRfaSA9IGxlZnQgKyBpO1xuXHRcdFx0XHRcdGNvbnN0IHJpZ2h0X2kgPSByaWdodCArIGk7XG5cdFx0XHRcdFx0Y29uc3QgbWluTGVmdFZhbHVlID0gZmxvYXQzMkFycmF5WyBsZWZ0X2kgXTtcblx0XHRcdFx0XHRjb25zdCBtYXhMZWZ0VmFsdWUgPSBmbG9hdDMyQXJyYXlbIGxlZnRfaSArIDMgXTtcblx0XHRcdFx0XHRjb25zdCBtaW5SaWdodFZhbHVlID0gZmxvYXQzMkFycmF5WyByaWdodF9pIF07XG5cdFx0XHRcdFx0Y29uc3QgbWF4UmlnaHRWYWx1ZSA9IGZsb2F0MzJBcnJheVsgcmlnaHRfaSArIDMgXTtcblxuXHRcdFx0XHRcdGZsb2F0MzJBcnJheVsgbm9kZUluZGV4MzIgKyBpIF0gPSBtaW5MZWZ0VmFsdWUgPCBtaW5SaWdodFZhbHVlID8gbWluTGVmdFZhbHVlIDogbWluUmlnaHRWYWx1ZTtcblx0XHRcdFx0XHRmbG9hdDMyQXJyYXlbIG5vZGVJbmRleDMyICsgaSArIDMgXSA9IG1heExlZnRWYWx1ZSA+IG1heFJpZ2h0VmFsdWUgPyBtYXhMZWZ0VmFsdWUgOiBtYXhSaWdodFZhbHVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0fVxuXG5cdFx0XHRyZXR1cm4gZGlkQ2hhbmdlO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5leHBvcnQgeyByZWZpdF9pbmRpcmVjdCB9O1xuIiwgImltcG9ydCB7IGludGVyc2VjdHNOb2RlQm91bmRzIH0gZnJvbSAnLi4vdXRpbHMvaW50ZXJzZWN0VXRpbHMuanMnO1xuaW1wb3J0IHsgSVNfTEVBRiwgT0ZGU0VULCBDT1VOVCwgTEVGVF9OT0RFLCBSSUdIVF9OT0RFIH0gZnJvbSAnLi4vdXRpbHMvbm9kZUJ1ZmZlclV0aWxzLmpzJztcbmltcG9ydCB7IEJ1ZmZlclN0YWNrIH0gZnJvbSAnLi4vdXRpbHMvQnVmZmVyU3RhY2suanMnO1xuaW1wb3J0ICcuLi91dGlscy9pdGVyYXRpb25VdGlscy5nZW5lcmF0ZWQuanMnO1xuaW1wb3J0IHsgaW50ZXJzZWN0VHJpc19pbmRpcmVjdCB9IGZyb20gJy4uL3V0aWxzL2l0ZXJhdGlvblV0aWxzX2luZGlyZWN0LmdlbmVyYXRlZC5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0LnRlbXBsYXRlLmpzXCIuICovXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuXG5mdW5jdGlvbiByYXljYXN0X2luZGlyZWN0KCBidmgsIHJvb3QsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApIHtcblxuXHRCdWZmZXJTdGFjay5zZXRCdWZmZXIoIGJ2aC5fcm9vdHNbIHJvb3QgXSApO1xuXHRpZiAoIGludGVyc2VjdHNOb2RlQm91bmRzKCAwLCBCdWZmZXJTdGFjay5mbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICkgKSB7XG5cblx0XHRfcmF5Y2FzdCggMCwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBpbnRlcnNlY3RzLCBuZWFyLCBmYXIgKTtcblxuXHR9XG5cblx0QnVmZmVyU3RhY2suY2xlYXJCdWZmZXIoKTtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdCggbm9kZUluZGV4MzIsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICkge1xuXG5cdGNvbnN0IHsgZmxvYXQzMkFycmF5LCB1aW50MTZBcnJheSwgdWludDMyQXJyYXkgfSA9IEJ1ZmZlclN0YWNrO1xuXHRjb25zdCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblx0Y29uc3QgaXNMZWFmID0gSVNfTEVBRiggbm9kZUluZGV4MTYsIHVpbnQxNkFycmF5ICk7XG5cdGlmICggaXNMZWFmICkge1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdGludGVyc2VjdFRyaXNfaW5kaXJlY3QoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Y29uc3QgbGVmdEluZGV4ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIGxlZnRJbmRleCwgZmxvYXQzMkFycmF5LCByYXksIG5lYXIsIGZhciApICkge1xuXG5cdFx0XHRfcmF5Y2FzdCggbGVmdEluZGV4LCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIGludGVyc2VjdHMsIG5lYXIsIGZhciApO1xuXG5cdFx0fVxuXG5cdFx0Y29uc3QgcmlnaHRJbmRleCA9IFJJR0hUX05PREUoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIHJpZ2h0SW5kZXgsIGZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdFx0X3JheWNhc3QoIHJpZ2h0SW5kZXgsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgaW50ZXJzZWN0cywgbmVhciwgZmFyICk7XG5cblx0XHR9XG5cblx0fVxuXG59XG5cbmV4cG9ydCB7IHJheWNhc3RfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBJU19MRUFGLCBPRkZTRVQsIENPVU5ULCBTUExJVF9BWElTLCBMRUZUX05PREUsIFJJR0hUX05PREUgfSBmcm9tICcuLi91dGlscy9ub2RlQnVmZmVyVXRpbHMuanMnO1xuaW1wb3J0IHsgQnVmZmVyU3RhY2sgfSBmcm9tICcuLi91dGlscy9CdWZmZXJTdGFjay5qcyc7XG5pbXBvcnQgeyBpbnRlcnNlY3RzTm9kZUJvdW5kcyB9IGZyb20gJy4uL3V0aWxzL2ludGVyc2VjdFV0aWxzLmpzJztcbmltcG9ydCAnLi4vdXRpbHMvaXRlcmF0aW9uVXRpbHMuZ2VuZXJhdGVkLmpzJztcbmltcG9ydCB7IGludGVyc2VjdENsb3Nlc3RUcmlfaW5kaXJlY3QgfSBmcm9tICcuLi91dGlscy9pdGVyYXRpb25VdGlsc19pbmRpcmVjdC5nZW5lcmF0ZWQuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKiovXG4vKiBUaGlzIGZpbGUgaXMgZ2VuZXJhdGVkIGZyb20gXCJyYXljYXN0Rmlyc3QudGVtcGxhdGUuanNcIi4gKi9cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgX3h5ekZpZWxkcyA9IFsgJ3gnLCAneScsICd6JyBdO1xuXG5mdW5jdGlvbiByYXljYXN0Rmlyc3RfaW5kaXJlY3QoIGJ2aCwgcm9vdCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICkge1xuXG5cdEJ1ZmZlclN0YWNrLnNldEJ1ZmZlciggYnZoLl9yb290c1sgcm9vdCBdICk7XG5cblx0bGV0IHJlc3VsdCA9IG51bGw7XG5cdGlmICggaW50ZXJzZWN0c05vZGVCb3VuZHMoIDAsIEJ1ZmZlclN0YWNrLmZsb2F0MzJBcnJheSwgcmF5LCBuZWFyLCBmYXIgKSApIHtcblxuXHRcdHJlc3VsdCA9IF9yYXljYXN0Rmlyc3QoIDAsIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgbmVhciwgZmFyICk7XG5cblx0fVxuXG5cdEJ1ZmZlclN0YWNrLmNsZWFyQnVmZmVyKCk7XG5cblx0cmV0dXJuIHJlc3VsdDtcblxufVxuXG5mdW5jdGlvbiBfcmF5Y2FzdEZpcnN0KCBub2RlSW5kZXgzMiwgYnZoLCBtYXRlcmlhbE9yU2lkZSwgcmF5LCBuZWFyLCBmYXIgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCBvZmZzZXQgPSBPRkZTRVQoIG5vZGVJbmRleDMyLCB1aW50MzJBcnJheSApO1xuXHRcdGNvbnN0IGNvdW50ID0gQ09VTlQoIG5vZGVJbmRleDE2LCB1aW50MTZBcnJheSApO1xuXG5cdFx0cmV0dXJuIGludGVyc2VjdENsb3Nlc3RUcmlfaW5kaXJlY3QoIGJ2aCwgbWF0ZXJpYWxPclNpZGUsIHJheSwgb2Zmc2V0LCBjb3VudCwgbmVhciwgZmFyICk7XG5cblxuXHR9IGVsc2Uge1xuXG5cdFx0Ly8gY29uc2lkZXIgdGhlIHBvc2l0aW9uIG9mIHRoZSBzcGxpdCBwbGFuZSB3aXRoIHJlc3BlY3QgdG8gdGhlIG9uY29taW5nIHJheTsgd2hpY2hldmVyIGRpcmVjdGlvblxuXHRcdC8vIHRoZSByYXkgaXMgY29taW5nIGZyb20sIGxvb2sgZm9yIGFuIGludGVyc2VjdGlvbiBhbW9uZyB0aGF0IHNpZGUgb2YgdGhlIHRyZWUgZmlyc3Rcblx0XHRjb25zdCBzcGxpdEF4aXMgPSBTUExJVF9BWElTKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCB4eXpBeGlzID0gX3h5ekZpZWxkc1sgc3BsaXRBeGlzIF07XG5cdFx0Y29uc3QgcmF5RGlyID0gcmF5LmRpcmVjdGlvblsgeHl6QXhpcyBdO1xuXHRcdGNvbnN0IGxlZnRUb1JpZ2h0ID0gcmF5RGlyID49IDA7XG5cblx0XHQvLyBjMSBpcyB0aGUgY2hpbGQgdG8gY2hlY2sgZmlyc3Rcblx0XHRsZXQgYzEsIGMyO1xuXHRcdGlmICggbGVmdFRvUmlnaHQgKSB7XG5cblx0XHRcdGMxID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdFx0YzIgPSBSSUdIVF9OT0RFKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdGMxID0gUklHSFRfTk9ERSggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cdFx0XHRjMiA9IExFRlRfTk9ERSggbm9kZUluZGV4MzIgKTtcblxuXHRcdH1cblxuXHRcdGNvbnN0IGMxSW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c05vZGVCb3VuZHMoIGMxLCBmbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICk7XG5cdFx0Y29uc3QgYzFSZXN1bHQgPSBjMUludGVyc2VjdGlvbiA/IF9yYXljYXN0Rmlyc3QoIGMxLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG5lYXIsIGZhciApIDogbnVsbDtcblxuXHRcdC8vIGlmIHdlIGdvdCBhbiBpbnRlcnNlY3Rpb24gaW4gdGhlIGZpcnN0IG5vZGUgYW5kIGl0J3MgY2xvc2VyIHRoYW4gdGhlIHNlY29uZCBub2RlJ3MgYm91bmRpbmdcblx0XHQvLyBib3gsIHdlIGRvbid0IG5lZWQgdG8gY29uc2lkZXIgdGhlIHNlY29uZCBub2RlIGJlY2F1c2UgaXQgY291bGRuJ3QgcG9zc2libHkgYmUgYSBiZXR0ZXIgcmVzdWx0XG5cdFx0aWYgKCBjMVJlc3VsdCApIHtcblxuXHRcdFx0Ly8gY2hlY2sgaWYgdGhlIHBvaW50IGlzIHdpdGhpbiB0aGUgc2Vjb25kIGJvdW5kc1xuXHRcdFx0Ly8gXCJwb2ludFwiIGlzIGluIHRoZSBsb2NhbCBmcmFtZSBvZiB0aGUgYnZoXG5cdFx0XHRjb25zdCBwb2ludCA9IGMxUmVzdWx0LnBvaW50WyB4eXpBeGlzIF07XG5cdFx0XHRjb25zdCBpc091dHNpZGUgPSBsZWZ0VG9SaWdodCA/XG5cdFx0XHRcdHBvaW50IDw9IGZsb2F0MzJBcnJheVsgYzIgKyBzcGxpdEF4aXMgXSA6IC8vIG1pbiBib3VuZGluZyBkYXRhXG5cdFx0XHRcdHBvaW50ID49IGZsb2F0MzJBcnJheVsgYzIgKyBzcGxpdEF4aXMgKyAzIF07IC8vIG1heCBib3VuZGluZyBkYXRhXG5cblx0XHRcdGlmICggaXNPdXRzaWRlICkge1xuXG5cdFx0XHRcdHJldHVybiBjMVJlc3VsdDtcblxuXHRcdFx0fVxuXG5cdFx0fVxuXG5cdFx0Ly8gZWl0aGVyIHRoZXJlIHdhcyBubyBpbnRlcnNlY3Rpb24gaW4gdGhlIGZpcnN0IG5vZGUsIG9yIHRoZXJlIGNvdWxkIHN0aWxsIGJlIGEgY2xvc2VyXG5cdFx0Ly8gaW50ZXJzZWN0aW9uIGluIHRoZSBzZWNvbmQsIHNvIGNoZWNrIHRoZSBzZWNvbmQgbm9kZSBhbmQgdGhlbiB0YWtlIHRoZSBiZXR0ZXIgb2YgdGhlIHR3b1xuXHRcdGNvbnN0IGMySW50ZXJzZWN0aW9uID0gaW50ZXJzZWN0c05vZGVCb3VuZHMoIGMyLCBmbG9hdDMyQXJyYXksIHJheSwgbmVhciwgZmFyICk7XG5cdFx0Y29uc3QgYzJSZXN1bHQgPSBjMkludGVyc2VjdGlvbiA/IF9yYXljYXN0Rmlyc3QoIGMyLCBidmgsIG1hdGVyaWFsT3JTaWRlLCByYXksIG5lYXIsIGZhciApIDogbnVsbDtcblxuXHRcdGlmICggYzFSZXN1bHQgJiYgYzJSZXN1bHQgKSB7XG5cblx0XHRcdHJldHVybiBjMVJlc3VsdC5kaXN0YW5jZSA8PSBjMlJlc3VsdC5kaXN0YW5jZSA/IGMxUmVzdWx0IDogYzJSZXN1bHQ7XG5cblx0XHR9IGVsc2Uge1xuXG5cdFx0XHRyZXR1cm4gYzFSZXN1bHQgfHwgYzJSZXN1bHQgfHwgbnVsbDtcblxuXHRcdH1cblxuXHR9XG5cbn1cblxuZXhwb3J0IHsgcmF5Y2FzdEZpcnN0X2luZGlyZWN0IH07XG4iLCAiaW1wb3J0IHsgQm94MywgTWF0cml4NCB9IGZyb20gJ3RocmVlJztcbmltcG9ydCB7IE9yaWVudGVkQm94IH0gZnJvbSAnLi4vLi4vbWF0aC9PcmllbnRlZEJveC5qcyc7XG5pbXBvcnQgeyBFeHRlbmRlZFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vbWF0aC9FeHRlbmRlZFRyaWFuZ2xlLmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgYXJyYXlUb0JveCB9IGZyb20gJy4uLy4uL3V0aWxzL0FycmF5Qm94VXRpbGl0aWVzLmpzJztcbmltcG9ydCB7IElTX0xFQUYsIE9GRlNFVCwgQ09VTlQsIEJPVU5ESU5HX0RBVEFfSU5ERVgsIExFRlRfTk9ERSwgUklHSFRfTk9ERSB9IGZyb20gJy4uL3V0aWxzL25vZGVCdWZmZXJVdGlscy5qcyc7XG5pbXBvcnQgeyBCdWZmZXJTdGFjayB9IGZyb20gJy4uL3V0aWxzL0J1ZmZlclN0YWNrLmpzJztcbmltcG9ydCB7IGdldFRyaUNvdW50IH0gZnJvbSAnLi4vYnVpbGQvZ2VvbWV0cnlVdGlscy5qcyc7XG5cbi8qKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cbi8qIFRoaXMgZmlsZSBpcyBnZW5lcmF0ZWQgZnJvbSBcImludGVyc2VjdHNHZW9tZXRyeS50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogZXNsaW50LWRpc2FibGUgaW5kZW50ICovXG5cbmNvbnN0IGJvdW5kaW5nQm94ID0gLyogQF9fUFVSRV9fICovIG5ldyBCb3gzKCk7XG5jb25zdCB0cmlhbmdsZSA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgRXh0ZW5kZWRUcmlhbmdsZSgpO1xuY29uc3QgdHJpYW5nbGUyID0gLyogQF9fUFVSRV9fICovIG5ldyBFeHRlbmRlZFRyaWFuZ2xlKCk7XG5jb25zdCBpbnZlcnRlZE1hdCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuXG5jb25zdCBvYmIgPSAvKiBAX19QVVJFX18gKi8gbmV3IE9yaWVudGVkQm94KCk7XG5jb25zdCBvYmIyID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuXG5mdW5jdGlvbiBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QoIGJ2aCwgcm9vdCwgb3RoZXJHZW9tZXRyeSwgZ2VvbWV0cnlUb0J2aCApIHtcblxuXHRCdWZmZXJTdGFjay5zZXRCdWZmZXIoIGJ2aC5fcm9vdHNbIHJvb3QgXSApO1xuXHRjb25zdCByZXN1bHQgPSBfaW50ZXJzZWN0c0dlb21ldHJ5KCAwLCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmggKTtcblx0QnVmZmVyU3RhY2suY2xlYXJCdWZmZXIoKTtcblxuXHRyZXR1cm4gcmVzdWx0O1xuXG59XG5cbmZ1bmN0aW9uIF9pbnRlcnNlY3RzR2VvbWV0cnkoIG5vZGVJbmRleDMyLCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiA9IG51bGwgKSB7XG5cblx0Y29uc3QgeyBmbG9hdDMyQXJyYXksIHVpbnQxNkFycmF5LCB1aW50MzJBcnJheSB9ID0gQnVmZmVyU3RhY2s7XG5cdGxldCBub2RlSW5kZXgxNiA9IG5vZGVJbmRleDMyICogMjtcblxuXHRpZiAoIGNhY2hlZE9iYiA9PT0gbnVsbCApIHtcblxuXHRcdGlmICggISBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94ICkge1xuXG5cdFx0XHRvdGhlckdlb21ldHJ5LmNvbXB1dGVCb3VuZGluZ0JveCgpO1xuXG5cdFx0fVxuXG5cdFx0b2JiLnNldCggb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveC5taW4sIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWF4LCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0Y2FjaGVkT2JiID0gb2JiO1xuXG5cdH1cblxuXHRjb25zdCBpc0xlYWYgPSBJU19MRUFGKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblx0aWYgKCBpc0xlYWYgKSB7XG5cblx0XHRjb25zdCB0aGlzR2VvbWV0cnkgPSBidmguZ2VvbWV0cnk7XG5cdFx0Y29uc3QgdGhpc0luZGV4ID0gdGhpc0dlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IHRoaXNQb3MgPSB0aGlzR2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblxuXHRcdGNvbnN0IG90aGVySW5kZXggPSBvdGhlckdlb21ldHJ5LmluZGV4O1xuXHRcdGNvbnN0IG90aGVyUG9zID0gb3RoZXJHZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXG5cdFx0Y29uc3Qgb2Zmc2V0ID0gT0ZGU0VUKCBub2RlSW5kZXgzMiwgdWludDMyQXJyYXkgKTtcblx0XHRjb25zdCBjb3VudCA9IENPVU5UKCBub2RlSW5kZXgxNiwgdWludDE2QXJyYXkgKTtcblxuXHRcdC8vIGdldCB0aGUgaW52ZXJzZSBvZiB0aGUgZ2VvbWV0cnkgbWF0cml4IHNvIHdlIGNhbiB0cmFuc2Zvcm0gb3VyIHRyaWFuZ2xlcyBpbnRvIHRoZVxuXHRcdC8vIGdlb21ldHJ5IHNwYWNlIHdlJ3JlIHRyeWluZyB0byB0ZXN0LiBXZSBhc3N1bWUgdGhlcmUgYXJlIGZld2VyIHRyaWFuZ2xlcyBiZWluZyBjaGVja2VkXG5cdFx0Ly8gaGVyZS5cblx0XHRpbnZlcnRlZE1hdC5jb3B5KCBnZW9tZXRyeVRvQnZoICkuaW52ZXJ0KCk7XG5cblx0XHRpZiAoIG90aGVyR2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0Ly8gaWYgdGhlcmUncyBhIGJvdW5kcyB0cmVlXG5cdFx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBub2RlSW5kZXgzMiApLCBmbG9hdDMyQXJyYXksIG9iYjIgKTtcblx0XHRcdG9iYjIubWF0cml4LmNvcHkoIGludmVydGVkTWF0ICk7XG5cdFx0XHRvYmIyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0Ly8gVE9ETzogdXNlIGEgdHJpYW5nbGUgaXRlcmF0aW9uIGZ1bmN0aW9uIGhlcmVcblx0XHRcdGNvbnN0IHJlcyA9IG90aGVyR2VvbWV0cnkuYm91bmRzVHJlZS5zaGFwZWNhc3QoIHtcblxuXHRcdFx0XHRpbnRlcnNlY3RzQm91bmRzOiBib3ggPT4gb2JiMi5pbnRlcnNlY3RzQm94KCBib3ggKSxcblxuXHRcdFx0XHRpbnRlcnNlY3RzVHJpYW5nbGU6IHRyaSA9PiB7XG5cblx0XHRcdFx0XHR0cmkuYS5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkuYy5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHR0cmkubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdC8vIHRoaXMgdHJpYW5nbGUgbmVlZHMgdG8gYmUgdHJhbnNmb3JtZWQgaW50byB0aGUgY3VycmVudCBCVkggY29vcmRpbmF0ZSBmcmFtZVxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cdFx0XHRcdFx0XHRpZiAoIHRyaS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHR9XG5cblxuXHRcdFx0XHRcdHJldHVybiBmYWxzZTtcblxuXHRcdFx0XHR9XG5cblx0XHRcdH0gKTtcblxuXHRcdFx0cmV0dXJuIHJlcztcblxuXHRcdH0gZWxzZSB7XG5cblx0XHRcdC8vIGlmIHdlJ3JlIGp1c3QgZGVhbGluZyB3aXRoIHJhdyBnZW9tZXRyeVxuXHRcdFx0Y29uc3Qgb3RoZXJUcmlhbmdsZUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblxuXHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBjb3VudCArIG9mZnNldDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0Ly8gdGhpcyB0cmlhbmdsZSBuZWVkcyB0byBiZSB0cmFuc2Zvcm1lZCBpbnRvIHRoZSBjdXJyZW50IEJWSCBjb29yZGluYXRlIGZyYW1lXG5cdFx0XHRcdGNvbnN0IHRpID0gYnZoLnJlc29sdmVUcmlhbmdsZUluZGV4KCBpICk7XG5cdFx0XHRcdHNldFRyaWFuZ2xlKCB0cmlhbmdsZSwgMyAqIHRpLCB0aGlzSW5kZXgsIHRoaXNQb3MgKTtcblxuXG5cdFx0XHRcdHRyaWFuZ2xlLmEuYXBwbHlNYXRyaXg0KCBpbnZlcnRlZE1hdCApO1xuXHRcdFx0XHR0cmlhbmdsZS5iLmFwcGx5TWF0cml4NCggaW52ZXJ0ZWRNYXQgKTtcblx0XHRcdFx0dHJpYW5nbGUuYy5hcHBseU1hdHJpeDQoIGludmVydGVkTWF0ICk7XG5cdFx0XHRcdHRyaWFuZ2xlLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IG90aGVyVHJpYW5nbGVDb3VudCAqIDM7IGkyIDwgbDI7IGkyICs9IDMgKSB7XG5cblx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCBpMiwgb3RoZXJJbmRleCwgb3RoZXJQb3MgKTtcblx0XHRcdFx0XHR0cmlhbmdsZTIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0aWYgKCB0cmlhbmdsZS5pbnRlcnNlY3RzVHJpYW5nbGUoIHRyaWFuZ2xlMiApICkge1xuXG5cdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH1cblxuXG5cdFx0fVxuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zdCBsZWZ0ID0gTEVGVF9OT0RFKCBub2RlSW5kZXgzMiApO1xuXHRcdGNvbnN0IHJpZ2h0ID0gUklHSFRfTk9ERSggbm9kZUluZGV4MzIsIHVpbnQzMkFycmF5ICk7XG5cblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCBsZWZ0ICksIGZsb2F0MzJBcnJheSwgYm91bmRpbmdCb3ggKTtcblx0XHRjb25zdCBsZWZ0SW50ZXJzZWN0aW9uID1cblx0XHRcdGNhY2hlZE9iYi5pbnRlcnNlY3RzQm94KCBib3VuZGluZ0JveCApICYmXG5cdFx0XHRfaW50ZXJzZWN0c0dlb21ldHJ5KCBsZWZ0LCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiApO1xuXG5cdFx0aWYgKCBsZWZ0SW50ZXJzZWN0aW9uICkgcmV0dXJuIHRydWU7XG5cblx0XHRhcnJheVRvQm94KCBCT1VORElOR19EQVRBX0lOREVYKCByaWdodCApLCBmbG9hdDMyQXJyYXksIGJvdW5kaW5nQm94ICk7XG5cdFx0Y29uc3QgcmlnaHRJbnRlcnNlY3Rpb24gPVxuXHRcdFx0Y2FjaGVkT2JiLmludGVyc2VjdHNCb3goIGJvdW5kaW5nQm94ICkgJiZcblx0XHRcdF9pbnRlcnNlY3RzR2VvbWV0cnkoIHJpZ2h0LCBidmgsIG90aGVyR2VvbWV0cnksIGdlb21ldHJ5VG9CdmgsIGNhY2hlZE9iYiApO1xuXG5cdFx0aWYgKCByaWdodEludGVyc2VjdGlvbiApIHJldHVybiB0cnVlO1xuXG5cdFx0cmV0dXJuIGZhbHNlO1xuXG5cdH1cblxufVxuXG5leHBvcnQgeyBpbnRlcnNlY3RzR2VvbWV0cnlfaW5kaXJlY3QgfTtcbiIsICJpbXBvcnQgeyBNYXRyaXg0LCBWZWN0b3IzIH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgT3JpZW50ZWRCb3ggfSBmcm9tICcuLi8uLi9tYXRoL09yaWVudGVkQm94LmpzJztcbmltcG9ydCB7IHNldFRyaWFuZ2xlIH0gZnJvbSAnLi4vLi4vdXRpbHMvVHJpYW5nbGVVdGlsaXRpZXMuanMnO1xuaW1wb3J0IHsgZ2V0VHJpQ291bnQgfSBmcm9tICcuLi9idWlsZC9nZW9tZXRyeVV0aWxzLmpzJztcbmltcG9ydCB7IEV4dGVuZGVkVHJpYW5nbGVQb29sIH0gZnJvbSAnLi4vLi4vdXRpbHMvRXh0ZW5kZWRUcmlhbmdsZVBvb2wuanMnO1xuXG4vKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqL1xuLyogVGhpcyBmaWxlIGlzIGdlbmVyYXRlZCBmcm9tIFwiY2xvc2VzdFBvaW50VG9HZW9tZXRyeS50ZW1wbGF0ZS5qc1wiLiAqL1xuLyoqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKioqKi9cblxuY29uc3QgdGVtcE1hdHJpeCA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgTWF0cml4NCgpO1xuY29uc3Qgb2JiID0gLyogQF9fUFVSRV9fICovIG5ldyBPcmllbnRlZEJveCgpO1xuY29uc3Qgb2JiMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgT3JpZW50ZWRCb3goKTtcbmNvbnN0IHRlbXAxID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5jb25zdCB0ZW1wMiA9IC8qIEBfX1BVUkVfXyAqLyBuZXcgVmVjdG9yMygpO1xuY29uc3QgdGVtcDMgPSAvKiBAX19QVVJFX18gKi8gbmV3IFZlY3RvcjMoKTtcbmNvbnN0IHRlbXA0ID0gLyogQF9fUFVSRV9fICovIG5ldyBWZWN0b3IzKCk7XG5cbmZ1bmN0aW9uIGNsb3Nlc3RQb2ludFRvR2VvbWV0cnlfaW5kaXJlY3QoXG5cdGJ2aCxcblx0b3RoZXJHZW9tZXRyeSxcblx0Z2VvbWV0cnlUb0J2aCxcblx0dGFyZ2V0MSA9IHsgfSxcblx0dGFyZ2V0MiA9IHsgfSxcblx0bWluVGhyZXNob2xkID0gMCxcblx0bWF4VGhyZXNob2xkID0gSW5maW5pdHksXG4pIHtcblxuXHRpZiAoICEgb3RoZXJHZW9tZXRyeS5ib3VuZGluZ0JveCApIHtcblxuXHRcdG90aGVyR2VvbWV0cnkuY29tcHV0ZUJvdW5kaW5nQm94KCk7XG5cblx0fVxuXG5cdG9iYi5zZXQoIG90aGVyR2VvbWV0cnkuYm91bmRpbmdCb3gubWluLCBvdGhlckdlb21ldHJ5LmJvdW5kaW5nQm94Lm1heCwgZ2VvbWV0cnlUb0J2aCApO1xuXHRvYmIubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdGNvbnN0IGdlb21ldHJ5ID0gYnZoLmdlb21ldHJ5O1xuXHRjb25zdCBwb3MgPSBnZW9tZXRyeS5hdHRyaWJ1dGVzLnBvc2l0aW9uO1xuXHRjb25zdCBpbmRleCA9IGdlb21ldHJ5LmluZGV4O1xuXHRjb25zdCBvdGhlclBvcyA9IG90aGVyR2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbjtcblx0Y29uc3Qgb3RoZXJJbmRleCA9IG90aGVyR2VvbWV0cnkuaW5kZXg7XG5cdGNvbnN0IHRyaWFuZ2xlID0gRXh0ZW5kZWRUcmlhbmdsZVBvb2wuZ2V0UHJpbWl0aXZlKCk7XG5cdGNvbnN0IHRyaWFuZ2xlMiA9IEV4dGVuZGVkVHJpYW5nbGVQb29sLmdldFByaW1pdGl2ZSgpO1xuXG5cdGxldCB0ZW1wVGFyZ2V0MSA9IHRlbXAxO1xuXHRsZXQgdGVtcFRhcmdldERlc3QxID0gdGVtcDI7XG5cdGxldCB0ZW1wVGFyZ2V0MiA9IG51bGw7XG5cdGxldCB0ZW1wVGFyZ2V0RGVzdDIgPSBudWxsO1xuXG5cdGlmICggdGFyZ2V0MiApIHtcblxuXHRcdHRlbXBUYXJnZXQyID0gdGVtcDM7XG5cdFx0dGVtcFRhcmdldERlc3QyID0gdGVtcDQ7XG5cblx0fVxuXG5cdGxldCBjbG9zZXN0RGlzdGFuY2UgPSBJbmZpbml0eTtcblx0bGV0IGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gbnVsbDtcblx0bGV0IGNsb3Nlc3REaXN0YW5jZU90aGVyVHJpSW5kZXggPSBudWxsO1xuXHR0ZW1wTWF0cml4LmNvcHkoIGdlb21ldHJ5VG9CdmggKS5pbnZlcnQoKTtcblx0b2JiMi5tYXRyaXguY29weSggdGVtcE1hdHJpeCApO1xuXHRidmguc2hhcGVjYXN0KFxuXHRcdHtcblxuXHRcdFx0Ym91bmRzVHJhdmVyc2VPcmRlcjogYm94ID0+IHtcblxuXHRcdFx0XHRyZXR1cm4gb2JiLmRpc3RhbmNlVG9Cb3goIGJveCApO1xuXG5cdFx0XHR9LFxuXG5cdFx0XHRpbnRlcnNlY3RzQm91bmRzOiAoIGJveCwgaXNMZWFmLCBzY29yZSApID0+IHtcblxuXHRcdFx0XHRpZiAoIHNjb3JlIDwgY2xvc2VzdERpc3RhbmNlICYmIHNjb3JlIDwgbWF4VGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0Ly8gaWYgd2Uga25vdyB0aGUgdHJpYW5nbGVzIG9mIHRoaXMgYm91bmRzIHdpbGwgYmUgaW50ZXJzZWN0ZWQgbmV4dCB0aGVuXG5cdFx0XHRcdFx0Ly8gc2F2ZSB0aGUgYm91bmRzIHRvIHVzZSBkdXJpbmcgdHJpYW5nbGUgY2hlY2tzLlxuXHRcdFx0XHRcdGlmICggaXNMZWFmICkge1xuXG5cdFx0XHRcdFx0XHRvYmIyLm1pbi5jb3B5KCBib3gubWluICk7XG5cdFx0XHRcdFx0XHRvYmIyLm1heC5jb3B5KCBib3gubWF4ICk7XG5cdFx0XHRcdFx0XHRvYmIyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdH1cblxuXHRcdFx0XHRyZXR1cm4gZmFsc2U7XG5cblx0XHRcdH0sXG5cblx0XHRcdGludGVyc2VjdHNSYW5nZTogKCBvZmZzZXQsIGNvdW50ICkgPT4ge1xuXG5cdFx0XHRcdGlmICggb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlICkge1xuXG5cdFx0XHRcdFx0Ly8gaWYgdGhlIG90aGVyIGdlb21ldHJ5IGhhcyBhIGJ2aCB0aGVuIHVzZSB0aGUgYWNjZWxlcmF0ZWQgcGF0aCB3aGVyZSB3ZSB1c2Ugc2hhcGVjYXN0IHRvIGZpbmRcblx0XHRcdFx0XHQvLyB0aGUgY2xvc2VzdCBib3VuZHMgaW4gdGhlIG90aGVyIGdlb21ldHJ5IHRvIGNoZWNrLlxuXHRcdFx0XHRcdGNvbnN0IG90aGVyQnZoID0gb3RoZXJHZW9tZXRyeS5ib3VuZHNUcmVlO1xuXHRcdFx0XHRcdHJldHVybiBvdGhlckJ2aC5zaGFwZWNhc3QoIHtcblx0XHRcdFx0XHRcdGJvdW5kc1RyYXZlcnNlT3JkZXI6IGJveCA9PiB7XG5cblx0XHRcdFx0XHRcdFx0cmV0dXJuIG9iYjIuZGlzdGFuY2VUb0JveCggYm94ICk7XG5cblx0XHRcdFx0XHRcdH0sXG5cblx0XHRcdFx0XHRcdGludGVyc2VjdHNCb3VuZHM6ICggYm94LCBpc0xlYWYsIHNjb3JlICkgPT4ge1xuXG5cdFx0XHRcdFx0XHRcdHJldHVybiBzY29yZSA8IGNsb3Nlc3REaXN0YW5jZSAmJiBzY29yZSA8IG1heFRocmVzaG9sZDtcblxuXHRcdFx0XHRcdFx0fSxcblxuXHRcdFx0XHRcdFx0aW50ZXJzZWN0c1JhbmdlOiAoIG90aGVyT2Zmc2V0LCBvdGhlckNvdW50ICkgPT4ge1xuXG5cdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpMiA9IG90aGVyT2Zmc2V0LCBsMiA9IG90aGVyT2Zmc2V0ICsgb3RoZXJDb3VudDsgaTIgPCBsMjsgaTIgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRjb25zdCB0aTIgPSBvdGhlckJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaTIgKTtcblx0XHRcdFx0XHRcdFx0XHRzZXRUcmlhbmdsZSggdHJpYW5nbGUyLCAzICogdGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmIuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLmMuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHRcdGZvciAoIGxldCBpID0gb2Zmc2V0LCBsID0gb2Zmc2V0ICsgY291bnQ7IGkgPCBsOyBpICsrICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCB0aSA9IGJ2aC5yZXNvbHZlVHJpYW5nbGVJbmRleCggaSApO1xuXHRcdFx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCAzICogdGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dHJpYW5nbGUubmVlZHNVcGRhdGUgPSB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRjb25zdCBkaXN0ID0gdHJpYW5nbGUuZGlzdGFuY2VUb1RyaWFuZ2xlKCB0cmlhbmdsZTIsIHRlbXBUYXJnZXQxLCB0ZW1wVGFyZ2V0MiApO1xuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHRlbXBUYXJnZXREZXN0MS5jb3B5KCB0ZW1wVGFyZ2V0MSApO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGlmICggdGVtcFRhcmdldERlc3QyICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZSA9IGRpc3Q7XG5cdFx0XHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRcdFx0Y2xvc2VzdERpc3RhbmNlT3RoZXJUcmlJbmRleCA9IGkyO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgbWluVGhyZXNob2xkICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0XHRcdHJldHVybiB0cnVlO1xuXG5cdFx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHR9LFxuXHRcdFx0XHRcdH0gKTtcblxuXHRcdFx0XHR9IGVsc2Uge1xuXG5cdFx0XHRcdFx0Ly8gSWYgbm8gYm91bmRzIHRyZWUgdGhlbiB3ZSdsbCBqdXN0IGNoZWNrIGV2ZXJ5IHRyaWFuZ2xlLlxuXHRcdFx0XHRcdGNvbnN0IHRyaUNvdW50ID0gZ2V0VHJpQ291bnQoIG90aGVyR2VvbWV0cnkgKTtcblx0XHRcdFx0XHRmb3IgKCBsZXQgaTIgPSAwLCBsMiA9IHRyaUNvdW50OyBpMiA8IGwyOyBpMiArKyApIHtcblxuXHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlMiwgMyAqIGkyLCBvdGhlckluZGV4LCBvdGhlclBvcyApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLmEuYXBwbHlNYXRyaXg0KCBnZW9tZXRyeVRvQnZoICk7XG5cdFx0XHRcdFx0XHR0cmlhbmdsZTIuYi5hcHBseU1hdHJpeDQoIGdlb21ldHJ5VG9CdmggKTtcblx0XHRcdFx0XHRcdHRyaWFuZ2xlMi5jLmFwcGx5TWF0cml4NCggZ2VvbWV0cnlUb0J2aCApO1xuXHRcdFx0XHRcdFx0dHJpYW5nbGUyLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0Zm9yICggbGV0IGkgPSBvZmZzZXQsIGwgPSBvZmZzZXQgKyBjb3VudDsgaSA8IGw7IGkgKysgKSB7XG5cblx0XHRcdFx0XHRcdFx0Y29uc3QgdGkgPSBidmgucmVzb2x2ZVRyaWFuZ2xlSW5kZXgoIGkgKTtcblx0XHRcdFx0XHRcdFx0c2V0VHJpYW5nbGUoIHRyaWFuZ2xlLCAzICogdGksIGluZGV4LCBwb3MgKTtcblxuXHRcdFx0XHRcdFx0XHR0cmlhbmdsZS5uZWVkc1VwZGF0ZSA9IHRydWU7XG5cblx0XHRcdFx0XHRcdFx0Y29uc3QgZGlzdCA9IHRyaWFuZ2xlLmRpc3RhbmNlVG9UcmlhbmdsZSggdHJpYW5nbGUyLCB0ZW1wVGFyZ2V0MSwgdGVtcFRhcmdldDIgKTtcblx0XHRcdFx0XHRcdFx0aWYgKCBkaXN0IDwgY2xvc2VzdERpc3RhbmNlICkge1xuXG5cdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QxLmNvcHkoIHRlbXBUYXJnZXQxICk7XG5cblx0XHRcdFx0XHRcdFx0XHRpZiAoIHRlbXBUYXJnZXREZXN0MiApIHtcblxuXHRcdFx0XHRcdFx0XHRcdFx0dGVtcFRhcmdldERlc3QyLmNvcHkoIHRlbXBUYXJnZXQyICk7XG5cblx0XHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2UgPSBkaXN0O1xuXHRcdFx0XHRcdFx0XHRcdGNsb3Nlc3REaXN0YW5jZVRyaUluZGV4ID0gaTtcblx0XHRcdFx0XHRcdFx0XHRjbG9zZXN0RGlzdGFuY2VPdGhlclRyaUluZGV4ID0gaTI7XG5cblx0XHRcdFx0XHRcdFx0fVxuXG5cdFx0XHRcdFx0XHRcdC8vIHN0b3AgdHJhdmVyc2FsIGlmIHdlIGZpbmQgYSBwb2ludCB0aGF0J3MgdW5kZXIgdGhlIGdpdmVuIHRocmVzaG9sZFxuXHRcdFx0XHRcdFx0XHRpZiAoIGRpc3QgPCBtaW5UaHJlc2hvbGQgKSB7XG5cblx0XHRcdFx0XHRcdFx0XHRyZXR1cm4gdHJ1ZTtcblxuXHRcdFx0XHRcdFx0XHR9XG5cblx0XHRcdFx0XHRcdH1cblxuXHRcdFx0XHRcdH1cblxuXHRcdFx0XHR9XG5cblx0XHRcdH0sXG5cblx0XHR9XG5cblx0KTtcblxuXHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZSApO1xuXHRFeHRlbmRlZFRyaWFuZ2xlUG9vbC5yZWxlYXNlUHJpbWl0aXZlKCB0cmlhbmdsZTIgKTtcblxuXHRpZiAoIGNsb3Nlc3REaXN0YW5jZSA9PT0gSW5maW5pdHkgKSB7XG5cblx0XHRyZXR1cm4gbnVsbDtcblxuXHR9XG5cblx0aWYgKCAhIHRhcmdldDEucG9pbnQgKSB7XG5cblx0XHR0YXJnZXQxLnBvaW50ID0gdGVtcFRhcmdldERlc3QxLmNsb25lKCk7XG5cblx0fSBlbHNlIHtcblxuXHRcdHRhcmdldDEucG9pbnQuY29weSggdGVtcFRhcmdldERlc3QxICk7XG5cblx0fVxuXG5cdHRhcmdldDEuZGlzdGFuY2UgPSBjbG9zZXN0RGlzdGFuY2UsXG5cdHRhcmdldDEuZmFjZUluZGV4ID0gY2xvc2VzdERpc3RhbmNlVHJpSW5kZXg7XG5cblx0aWYgKCB0YXJnZXQyICkge1xuXG5cdFx0aWYgKCAhIHRhcmdldDIucG9pbnQgKSB0YXJnZXQyLnBvaW50ID0gdGVtcFRhcmdldERlc3QyLmNsb25lKCk7XG5cdFx0ZWxzZSB0YXJnZXQyLnBvaW50LmNvcHkoIHRlbXBUYXJnZXREZXN0MiApO1xuXHRcdHRhcmdldDIucG9pbnQuYXBwbHlNYXRyaXg0KCB0ZW1wTWF0cml4ICk7XG5cdFx0dGVtcFRhcmdldERlc3QxLmFwcGx5TWF0cml4NCggdGVtcE1hdHJpeCApO1xuXHRcdHRhcmdldDIuZGlzdGFuY2UgPSB0ZW1wVGFyZ2V0RGVzdDEuc3ViKCB0YXJnZXQyLnBvaW50ICkubGVuZ3RoKCk7XG5cdFx0dGFyZ2V0Mi5mYWNlSW5kZXggPSBjbG9zZXN0RGlzdGFuY2VPdGhlclRyaUluZGV4O1xuXG5cdH1cblxuXHRyZXR1cm4gdGFyZ2V0MTtcblxufVxuXG5leHBvcnQgeyBjbG9zZXN0UG9pbnRUb0dlb21ldHJ5X2luZGlyZWN0IH07XG4iLCAiLy8gY29udmVydHMgdGhlIGdpdmVuIEJWSCByYXljYXN0IGludGVyc2VjdGlvbiB0byBhbGlnbiB3aXRoIHRoZSB0aHJlZS5qcyByYXljYXN0XG4vLyBzdHJ1Y3R1cmUgKGluY2x1ZGUgb2JqZWN0LCB3b3JsZCBzcGFjZSBkaXN0YW5jZSBhbmQgcG9pbnQpLlxuZXhwb3J0IGZ1bmN0aW9uIGNvbnZlcnRSYXljYXN0SW50ZXJzZWN0KCBoaXQsIG9iamVjdCwgcmF5Y2FzdGVyICkge1xuXG5cdGlmICggaGl0ID09PSBudWxsICkge1xuXG5cdFx0cmV0dXJuIG51bGw7XG5cblx0fVxuXG5cdGhpdC5wb2ludC5hcHBseU1hdHJpeDQoIG9iamVjdC5tYXRyaXhXb3JsZCApO1xuXHRoaXQuZGlzdGFuY2UgPSBoaXQucG9pbnQuZGlzdGFuY2VUbyggcmF5Y2FzdGVyLnJheS5vcmlnaW4gKTtcblx0aGl0Lm9iamVjdCA9IG9iamVjdDtcblxuXHRyZXR1cm4gaGl0O1xuXG59XG4iLCAiLyoqIEBpbXBvcnQgeyBSYXljYXN0ZXIsIEludGVyc2VjdGlvbiB9IGZyb20gJ3RocmVlJyAqL1xuLyoqIEBpbXBvcnQgeyBHZW9tZXRyeUJWSCB9IGZyb20gJy4uL2NvcmUvR2VvbWV0cnlCVkguanMnICovXG5pbXBvcnQgeyBNZXNoLCBQb2ludHMsIExpbmUsIExpbmVMb29wLCBMaW5lU2VnbWVudHMsIFNwaGVyZSwgQmF0Y2hlZE1lc2gsIFJFVklTSU9OIH0gZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgTWVzaEJWSCB9IGZyb20gJy4uL2NvcmUvTWVzaEJWSC5qcyc7XG5cbmNvbnN0IElTX1JFVklTSU9OXzE2NiA9IHBhcnNlSW50KCBSRVZJU0lPTiApID49IDE2NjtcblxuLy8gVE9ETzogaG93IGNhbiB3ZSBleHBhbmQgdGhlc2UgcmF5Y2FzdCBmdW5jdGlvbnM/XG5jb25zdCBfcmF5Y2FzdEZ1bmN0aW9ucyA9IHtcblx0J01lc2gnOiBNZXNoLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnTGluZSc6IExpbmUucHJvdG90eXBlLnJheWNhc3QsXG5cdCdMaW5lU2VnbWVudHMnOiBMaW5lU2VnbWVudHMucHJvdG90eXBlLnJheWNhc3QsXG5cdCdMaW5lTG9vcCc6IExpbmVMb29wLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnUG9pbnRzJzogUG9pbnRzLnByb3RvdHlwZS5yYXljYXN0LFxuXHQnQmF0Y2hlZE1lc2gnOiBCYXRjaGVkTWVzaC5wcm90b3R5cGUucmF5Y2FzdCxcbn07XG5cbmNvbnN0IF9tZXNoID0gLyogQF9fUFVSRV9fICovIG5ldyBNZXNoKCk7XG5jb25zdCBfYmF0Y2hJbnRlcnNlY3RzID0gW107XG5cbi8qKlxuICogQW4gYWNjZWxlcmF0ZWQgcmF5Y2FzdCBmdW5jdGlvbiB3aXRoIHRoZSBzYW1lIHNpZ25hdHVyZSBhcyBgVEhSRUUuTWVzaC5yYXljYXN0YC4gVXNlcyB0aGUgQlZIXG4gKiBmb3IgcmF5Y2FzdGluZyBpZiBpdCdzIGF2YWlsYWJsZSBvdGhlcndpc2UgaXQgZmFsbHMgYmFjayB0byB0aGUgYnVpbHQtaW4gYXBwcm9hY2guIFRoZSByZXN1bHRzXG4gKiBvZiB0aGUgZnVuY3Rpb24gYXJlIGRlc2lnbmVkIHRvIGJlIGlkZW50aWNhbCB0byB0aGUgcmVzdWx0cyBvZiB0aGUgY29udmVudGlvbmFsXG4gKiBgVEhSRUUuTWVzaC5yYXljYXN0YCByZXN1bHRzLlxuICpcbiAqIElmIHRoZSByYXljYXN0ZXIgb2JqZWN0IGJlaW5nIHVzZWQgaGFzIGEgcHJvcGVydHkgYGZpcnN0SGl0T25seWAgc2V0IHRvIGB0cnVlYCwgdGhlbiB0aGVcbiAqIHJheWNhc3Rpbmcgd2lsbCB0ZXJtaW5hdGUgYXMgc29vbiBhcyBpdCBmaW5kcyB0aGUgY2xvc2VzdCBpbnRlcnNlY3Rpb24gdG8gdGhlIHJheSdzIG9yaWdpbiBhbmRcbiAqIHJldHVybiBvbmx5IHRoYXQgaW50ZXJzZWN0aW9uLiBUaGlzIGlzIHR5cGljYWxseSBzZXZlcmFsIHRpbWVzIGZhc3RlciB0aGFuIHNlYXJjaGluZyBmb3IgYWxsXG4gKiBpbnRlcnNlY3Rpb25zLlxuICpcbiAqIEBzZWN0aW9uIEV4dGVuc2lvbiBVdGlsaXRpZXNcbiAqIEBwYXJhbSB7UmF5Y2FzdGVyfSByYXljYXN0ZXJcbiAqIEBwYXJhbSB7QXJyYXk8SW50ZXJzZWN0aW9uPn0gaW50ZXJzZWN0c1xuICogQHJldHVybnMge3ZvaWR9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBhY2NlbGVyYXRlZFJheWNhc3QoIHJheWNhc3RlciwgaW50ZXJzZWN0cyApIHtcblxuXHRpZiAoIHRoaXMuaXNCYXRjaGVkTWVzaCApIHtcblxuXHRcdGFjY2VsZXJhdGVkQmF0Y2hlZE1lc2hSYXljYXN0LmNhbGwoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRjb25zdCB7IGdlb21ldHJ5IH0gPSB0aGlzO1xuXHRcdGlmICggZ2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0Z2VvbWV0cnkuYm91bmRzVHJlZS5yYXljYXN0T2JqZWN0M0QoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdFx0fSBlbHNlIHtcblxuXHRcdFx0bGV0IHJheWNhc3RGdW5jdGlvbjtcblx0XHRcdGlmICggdGhpcyBpbnN0YW5jZW9mIE1lc2ggKSB7XG5cblx0XHRcdFx0cmF5Y2FzdEZ1bmN0aW9uID0gX3JheWNhc3RGdW5jdGlvbnMuTWVzaDtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIExpbmVTZWdtZW50cyApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5MaW5lU2VnbWVudHM7XG5cblx0XHRcdH0gZWxzZSBpZiAoIHRoaXMgaW5zdGFuY2VvZiBMaW5lTG9vcCApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5MaW5lTG9vcDtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIExpbmUgKSB7XG5cblx0XHRcdFx0cmF5Y2FzdEZ1bmN0aW9uID0gX3JheWNhc3RGdW5jdGlvbnMuTGluZTtcblxuXHRcdFx0fSBlbHNlIGlmICggdGhpcyBpbnN0YW5jZW9mIFBvaW50cyApIHtcblxuXHRcdFx0XHRyYXljYXN0RnVuY3Rpb24gPSBfcmF5Y2FzdEZ1bmN0aW9ucy5Qb2ludHM7XG5cblx0XHRcdH0gZWxzZSB7XG5cblx0XHRcdFx0dGhyb3cgbmV3IEVycm9yKCAnQlZIOiBGYWxsYmFjayByYXljYXN0IGZ1bmN0aW9uIG5vdCBmb3VuZC4nICk7XG5cblx0XHRcdH1cblxuXHRcdFx0cmF5Y2FzdEZ1bmN0aW9uLmNhbGwoIHRoaXMsIHJheWNhc3RlciwgaW50ZXJzZWN0cyApO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuXG5mdW5jdGlvbiBhY2NlbGVyYXRlZEJhdGNoZWRNZXNoUmF5Y2FzdCggcmF5Y2FzdGVyLCBpbnRlcnNlY3RzICkge1xuXG5cdGlmICggdGhpcy5ib3VuZHNUcmVlcyApIHtcblxuXHRcdC8vIFRPRE86IHJlbW92ZSB1c2Ugb2YgZ2VvbWV0cnkgaW5mbywgaW5zdGFuY2UgaW5mbyB3aGVuIHIxNzAgaXMgbWluaW11bSB2ZXJzaW9uXG5cdFx0Y29uc3QgYm91bmRzVHJlZXMgPSB0aGlzLmJvdW5kc1RyZWVzO1xuXHRcdGNvbnN0IGRyYXdJbmZvID0gdGhpcy5fZHJhd0luZm8gfHwgdGhpcy5faW5zdGFuY2VJbmZvO1xuXHRcdGNvbnN0IGRyYXdSYW5nZXMgPSB0aGlzLl9kcmF3UmFuZ2VzIHx8IHRoaXMuX2dlb21ldHJ5SW5mbztcblx0XHRjb25zdCBtYXRyaXhXb3JsZCA9IHRoaXMubWF0cml4V29ybGQ7XG5cblx0XHRfbWVzaC5tYXRlcmlhbCA9IHRoaXMubWF0ZXJpYWw7XG5cdFx0X21lc2guZ2VvbWV0cnkgPSB0aGlzLmdlb21ldHJ5O1xuXG5cdFx0Y29uc3Qgb2xkQm91bmRzVHJlZSA9IF9tZXNoLmdlb21ldHJ5LmJvdW5kc1RyZWU7XG5cdFx0Y29uc3Qgb2xkRHJhd1JhbmdlID0gX21lc2guZ2VvbWV0cnkuZHJhd1JhbmdlO1xuXG5cdFx0aWYgKCBfbWVzaC5nZW9tZXRyeS5ib3VuZGluZ1NwaGVyZSA9PT0gbnVsbCApIHtcblxuXHRcdFx0X21lc2guZ2VvbWV0cnkuYm91bmRpbmdTcGhlcmUgPSBuZXcgU3BoZXJlKCk7XG5cblx0XHR9XG5cblx0XHQvLyBUT0RPOiBwcm92aWRlIG5ldyBtZXRob2QgdG8gZ2V0IGluc3RhbmNlcyBjb3VudCBpbnN0ZWFkIG9mICdkcmF3SW5mby5sZW5ndGgnXG5cdFx0Zm9yICggbGV0IGkgPSAwLCBsID0gZHJhd0luZm8ubGVuZ3RoOyBpIDwgbDsgaSArKyApIHtcblxuXHRcdFx0aWYgKCAhIHRoaXMuZ2V0VmlzaWJsZUF0KCBpICkgKSB7XG5cblx0XHRcdFx0Y29udGludWU7XG5cblx0XHRcdH1cblxuXHRcdFx0Ly8gVE9ETzogdXNlIGdldEdlb21ldHJ5SW5kZXhcblx0XHRcdGNvbnN0IGdlb21ldHJ5SWQgPSBkcmF3SW5mb1sgaSBdLmdlb21ldHJ5SW5kZXg7XG5cblx0XHRcdF9tZXNoLmdlb21ldHJ5LmJvdW5kc1RyZWUgPSBib3VuZHNUcmVlc1sgZ2VvbWV0cnlJZCBdO1xuXG5cdFx0XHR0aGlzLmdldE1hdHJpeEF0KCBpLCBfbWVzaC5tYXRyaXhXb3JsZCApLnByZW11bHRpcGx5KCBtYXRyaXhXb3JsZCApO1xuXG5cdFx0XHRpZiAoICEgX21lc2guZ2VvbWV0cnkuYm91bmRzVHJlZSApIHtcblxuXHRcdFx0XHR0aGlzLmdldEJvdW5kaW5nQm94QXQoIGdlb21ldHJ5SWQsIF9tZXNoLmdlb21ldHJ5LmJvdW5kaW5nQm94ICk7XG5cdFx0XHRcdHRoaXMuZ2V0Qm91bmRpbmdTcGhlcmVBdCggZ2VvbWV0cnlJZCwgX21lc2guZ2VvbWV0cnkuYm91bmRpbmdTcGhlcmUgKTtcblxuXHRcdFx0XHRjb25zdCBkcmF3UmFuZ2UgPSBkcmF3UmFuZ2VzWyBnZW9tZXRyeUlkIF07XG5cdFx0XHRcdF9tZXNoLmdlb21ldHJ5LnNldERyYXdSYW5nZSggZHJhd1JhbmdlLnN0YXJ0LCBkcmF3UmFuZ2UuY291bnQgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRfbWVzaC5yYXljYXN0KCByYXljYXN0ZXIsIF9iYXRjaEludGVyc2VjdHMgKTtcblxuXHRcdFx0Zm9yICggbGV0IGogPSAwLCBsID0gX2JhdGNoSW50ZXJzZWN0cy5sZW5ndGg7IGogPCBsOyBqICsrICkge1xuXG5cdFx0XHRcdGNvbnN0IGludGVyc2VjdCA9IF9iYXRjaEludGVyc2VjdHNbIGogXTtcblx0XHRcdFx0aW50ZXJzZWN0Lm9iamVjdCA9IHRoaXM7XG5cdFx0XHRcdGludGVyc2VjdC5iYXRjaElkID0gaTtcblx0XHRcdFx0aW50ZXJzZWN0cy5wdXNoKCBpbnRlcnNlY3QgKTtcblxuXHRcdFx0fVxuXG5cdFx0XHRfYmF0Y2hJbnRlcnNlY3RzLmxlbmd0aCA9IDA7XG5cblx0XHR9XG5cblx0XHRfbWVzaC5nZW9tZXRyeS5ib3VuZHNUcmVlID0gb2xkQm91bmRzVHJlZTtcblx0XHRfbWVzaC5nZW9tZXRyeS5kcmF3UmFuZ2UgPSBvbGREcmF3UmFuZ2U7XG5cdFx0X21lc2gubWF0ZXJpYWwgPSBudWxsO1xuXHRcdF9tZXNoLmdlb21ldHJ5ID0gbnVsbDtcblxuXHR9IGVsc2Uge1xuXG5cdFx0X3JheWNhc3RGdW5jdGlvbnMuQmF0Y2hlZE1lc2guY2FsbCggdGhpcywgcmF5Y2FzdGVyLCBpbnRlcnNlY3RzICk7XG5cblx0fVxuXG59XG5cbi8qKlxuICogQSBwcmUtbWFkZSBCdWZmZXJHZW9tZXRyeSBleHRlbnNpb24gZnVuY3Rpb24gdGhhdCBidWlsZHMgYSBuZXcgQlZILCBhc3NpZ25zIGl0IHRvIGBib3VuZHNUcmVlYFxuICogZm9yIEJ1ZmZlckdlb21ldHJ5LCBhbmQgYXBwbGllcyB0aGUgbmV3IGluZGV4IGJ1ZmZlciB0byB0aGUgZ2VvbWV0cnkuIENvbXBhcmFibGUgdG9cbiAqIGBjb21wdXRlQm91bmRpbmdCb3hgIGFuZCBgY29tcHV0ZUJvdW5kaW5nU3BoZXJlYC5cbiAqXG4gKiBgYGBqc1xuICogVEhSRUUuQnVmZmVyR2VvbWV0cnkucHJvdG90eXBlLmNvbXB1dGVCb3VuZHNUcmVlID0gY29tcHV0ZUJvdW5kc1RyZWU7XG4gKiBgYGBcbiAqXG4gKiBAc2VjdGlvbiBFeHRlbnNpb24gVXRpbGl0aWVzXG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcmV0dXJucyB7R2VvbWV0cnlCVkh9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBjb21wdXRlQm91bmRzVHJlZSggb3B0aW9ucyA9IHt9ICkge1xuXG5cdGNvbnN0IHsgdHlwZSA9IE1lc2hCVkggfSA9IG9wdGlvbnM7XG5cdHRoaXMuYm91bmRzVHJlZSA9IG5ldyB0eXBlKCB0aGlzLCBvcHRpb25zICk7XG5cdHJldHVybiB0aGlzLmJvdW5kc1RyZWU7XG5cbn1cblxuLyoqXG4gKiBBIEJ1ZmZlckdlb21ldHJ5IGV4dGVuc2lvbiBmdW5jdGlvbiB0aGF0IGRpc3Bvc2VzIG9mIHRoZSBCVkguXG4gKlxuICogYGBganNcbiAqIFRIUkVFLkJ1ZmZlckdlb21ldHJ5LnByb3RvdHlwZS5kaXNwb3NlQm91bmRzVHJlZSA9IGRpc3Bvc2VCb3VuZHNUcmVlO1xuICogYGBgXG4gKlxuICogQHNlY3Rpb24gRXh0ZW5zaW9uIFV0aWxpdGllc1xuICogQHJldHVybnMge3ZvaWR9XG4gKi9cbmV4cG9ydCBmdW5jdGlvbiBkaXNwb3NlQm91bmRzVHJlZSgpIHtcblxuXHR0aGlzLmJvdW5kc1RyZWUgPSBudWxsO1xuXG59XG5cbi8qKlxuICogRXF1aXZhbGVudCBvZiBgY29tcHV0ZUJvdW5kc1RyZWVgIGZvciBgQmF0Y2hlZE1lc2hgLiBDcmVhdGVzIHRoZVxuICogYEJhdGNoZWRNZXNoLmJvdW5kc1RyZWVzYCBhcnJheSBpZiBpdCBkb2VzIG5vdCBleGlzdC4gSWYgYGluZGV4YCBpcyBgLTFgXG4gKiBCVkhzIGZvciBhbGwgYXZhaWxhYmxlIGdlb21ldHJpZXMgYXJlIGdlbmVyYXRlZCBhbmQgdGhlIGZ1bGwgYXJyYXkgaXNcbiAqIHJldHVybmVkOyBvdGhlcndpc2Ugb25seSB0aGUgQlZIIGF0IHRoYXQgZ2VvbWV0cnkgaW5kZXggaXMgZ2VuZXJhdGVkIGFuZFxuICogcmV0dXJuZWQuXG4gKlxuICogYGBganNcbiAqIFRIUkVFLkJhdGNoZWRNZXNoLnByb3RvdHlwZS5jb21wdXRlQm91bmRzVHJlZSA9IGNvbXB1dGVCYXRjaGVkQm91bmRzVHJlZTtcbiAqIGBgYFxuICpcbiAqIEBzZWN0aW9uIEV4dGVuc2lvbiBVdGlsaXRpZXNcbiAqIEBwYXJhbSB7bnVtYmVyfSBbaW5kZXg9LTFdXG4gKiBAcGFyYW0ge09iamVjdH0gW29wdGlvbnNdXG4gKiBAcmV0dXJucyB7R2VvbWV0cnlCVkggfCBBcnJheTxHZW9tZXRyeUJWSD4gfCBudWxsfVxuICovXG5leHBvcnQgZnVuY3Rpb24gY29tcHV0ZUJhdGNoZWRCb3VuZHNUcmVlKCBpbmRleCA9IC0gMSwgb3B0aW9ucyA9IHt9ICkge1xuXG5cdGlmICggISBJU19SRVZJU0lPTl8xNjYgKSB7XG5cblx0XHR0aHJvdyBuZXcgRXJyb3IoICdCYXRjaGVkTWVzaDogVGhyZWUgcjE2NisgaXMgcmVxdWlyZWQgdG8gY29tcHV0ZSBib3VuZHMgdHJlZXMuJyApO1xuXG5cdH1cblxuXHRvcHRpb25zID0ge1xuXHRcdC4uLm9wdGlvbnMsXG5cdFx0cmFuZ2U6IG51bGxcblx0fTtcblxuXHRjb25zdCBkcmF3UmFuZ2VzID0gdGhpcy5fZHJhd1JhbmdlcyB8fCB0aGlzLl9nZW9tZXRyeUluZm87XG5cdGNvbnN0IGdlb21ldHJ5Q291bnQgPSB0aGlzLl9nZW9tZXRyeUNvdW50O1xuXHRpZiAoICEgdGhpcy5ib3VuZHNUcmVlcyApIHtcblxuXHRcdHRoaXMuYm91bmRzVHJlZXMgPSBuZXcgQXJyYXkoIGdlb21ldHJ5Q291bnQgKS5maWxsKCBudWxsICk7XG5cblx0fVxuXG5cdGNvbnN0IGJvdW5kc1RyZWVzID0gdGhpcy5ib3VuZHNUcmVlcztcblx0d2hpbGUgKCBib3VuZHNUcmVlcy5sZW5ndGggPCBnZW9tZXRyeUNvdW50ICkge1xuXG5cdFx0Ym91bmRzVHJlZXMucHVzaCggbnVsbCApO1xuXG5cdH1cblxuXHRpZiAoIGluZGV4IDwgMCApIHtcblxuXHRcdGZvciAoIGxldCBpID0gMDsgaSA8IGdlb21ldHJ5Q291bnQ7IGkgKysgKSB7XG5cblx0XHRcdG9wdGlvbnMucmFuZ2UgPSBkcmF3UmFuZ2VzWyBpIF07XG5cdFx0XHRib3VuZHNUcmVlc1sgaSBdID0gbmV3IE1lc2hCVkgoIHRoaXMuZ2VvbWV0cnksIG9wdGlvbnMgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiBib3VuZHNUcmVlcztcblxuXHR9IGVsc2Uge1xuXG5cdFx0aWYgKCBpbmRleCA8IGRyYXdSYW5nZXMubGVuZ3RoICkge1xuXG5cdFx0XHRvcHRpb25zLnJhbmdlID0gZHJhd1Jhbmdlc1sgaW5kZXggXTtcblx0XHRcdGJvdW5kc1RyZWVzWyBpbmRleCBdID0gbmV3IE1lc2hCVkgoIHRoaXMuZ2VvbWV0cnksIG9wdGlvbnMgKTtcblxuXHRcdH1cblxuXHRcdHJldHVybiBib3VuZHNUcmVlc1sgaW5kZXggXSB8fCBudWxsO1xuXG5cdH1cblxufVxuXG4vKipcbiAqIEVxdWl2YWxlbnQgb2YgYGRpc3Bvc2VCb3VuZHNUcmVlYCBmb3IgYEJhdGNoZWRNZXNoYC4gU2V0cyBlbnRyaWVzIGluXG4gKiBgQmF0Y2hlZE1lc2guYm91bmRzVHJlZXNgIHRvIGBudWxsYC4gSWYgYGluZGV4YCBpcyBgLTFgIGFsbCBCVkhzIGFyZVxuICogZGlzcG9zZWQ7IG90aGVyd2lzZSBvbmx5IHRoZSBCVkggYXQgdGhhdCBnZW9tZXRyeSBpbmRleCBpcyBkaXNwb3NlZC5cbiAqXG4gKiBgYGBqc1xuICogVEhSRUUuQmF0Y2hlZE1lc2gucHJvdG90eXBlLmRpc3Bvc2VCb3VuZHNUcmVlID0gZGlzcG9zZUJhdGNoZWRCb3VuZHNUcmVlO1xuICogYGBgXG4gKlxuICogQHNlY3Rpb24gRXh0ZW5zaW9uIFV0aWxpdGllc1xuICogQHBhcmFtIHtudW1iZXJ9IFtpbmRleD0tMV1cbiAqIEByZXR1cm5zIHt2b2lkfVxuICovXG5leHBvcnQgZnVuY3Rpb24gZGlzcG9zZUJhdGNoZWRCb3VuZHNUcmVlKCBpbmRleCA9IC0gMSApIHtcblxuXHRpZiAoIGluZGV4IDwgMCApIHtcblxuXHRcdHRoaXMuYm91bmRzVHJlZXMuZmlsbCggbnVsbCApO1xuXG5cdH0gZWxzZSB7XG5cblx0XHRpZiAoIGluZGV4IDwgdGhpcy5ib3VuZHNUcmVlcy5sZW5ndGggKSB7XG5cblx0XHRcdHRoaXMuYm91bmRzVHJlZXNbIGluZGV4IF0gPSBudWxsO1xuXG5cdFx0fVxuXG5cdH1cblxufVxuIiwgImltcG9ydCB0eXBlIHsgQm9keVNwZWNpZXMsIEdhbWVTZXR0aW5ncyB9IGZyb20gJy4vdHlwZXMnO1xuXG50eXBlIFNmeEtleSA9XG4gIHwgJ3Bvc3Nlc3MnXG4gIHwgJ2V4aXQnXG4gIHwgJ3N0ZXBfZm94J1xuICB8ICdzdGVwX2h1bWFuJ1xuICB8ICdzdGVwX3N0b25lYmFjaydcbiAgfCAnZm94X2FiaWxpdHknXG4gIHwgJ3J1bmVfZ2F0ZSdcbiAgfCAnc21hc2gnXG4gIHwgJ2F3YWtlbmluZydcbiAgfCAndWlfY2xpY2snO1xuXG5jb25zdCBTRlhfVVJMUzogUmVjb3JkPFNmeEtleSwgc3RyaW5nPiA9IHtcbiAgcG9zc2VzczogJ2Fzc2V0cy9hdWRpby9zZnhfcG9zc2Vzcy53YXYnLFxuICBleGl0OiAnYXNzZXRzL2F1ZGlvL3NmeF9leGl0LndhdicsXG4gIHN0ZXBfZm94OiAnYXNzZXRzL2F1ZGlvL3NmeF9zdGVwX2ZveC53YXYnLFxuICBzdGVwX2h1bWFuOiAnYXNzZXRzL2F1ZGlvL3NmeF9zdGVwX2h1bWFuLndhdicsXG4gIHN0ZXBfc3RvbmViYWNrOiAnYXNzZXRzL2F1ZGlvL3NmeF9zdGVwX3N0b25lYmFjay53YXYnLFxuICBmb3hfYWJpbGl0eTogJ2Fzc2V0cy9hdWRpby9zZnhfZm94X2FiaWxpdHkud2F2JyxcbiAgcnVuZV9nYXRlOiAnYXNzZXRzL2F1ZGlvL3NmeF9ydW5lX2dhdGUud2F2JyxcbiAgc21hc2g6ICdhc3NldHMvYXVkaW8vc2Z4X3NtYXNoLndhdicsXG4gIGF3YWtlbmluZzogJ2Fzc2V0cy9hdWRpby9zZnhfYXdha2VuaW5nLndhdicsXG4gIHVpX2NsaWNrOiAnYXNzZXRzL2F1ZGlvL3NmeF91aV9jbGljay53YXYnLFxufTtcblxuZXhwb3J0IGNsYXNzIEF1ZGlvU3lzdGVtIHtcbiAgcHJpdmF0ZSBjdHg6IEF1ZGlvQ29udGV4dCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIG1hc3RlckdhaW46IEdhaW5Ob2RlIHwgbnVsbCA9IG51bGw7XG4gIHByaXZhdGUgc2Z4R2FpbjogR2Fpbk5vZGUgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBhbWJHYWluOiBHYWluTm9kZSB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIGJ1ZmZlcnMgPSBuZXcgTWFwPHN0cmluZywgQXVkaW9CdWZmZXI+KCk7XG4gIHByaXZhdGUgYW1iU291cmNlOiBBdWRpb0J1ZmZlclNvdXJjZU5vZGUgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBiZ21FbDogSFRNTEF1ZGlvRWxlbWVudCB8IG51bGwgPSBudWxsO1xuICBwcml2YXRlIHVubG9ja2VkID0gZmFsc2U7XG4gIHByaXZhdGUgbG9hZGluZ1N0YXJ0ZWQgPSBmYWxzZTtcbiAgcHJpdmF0ZSBzZXR0aW5nczogR2FtZVNldHRpbmdzO1xuXG4gIGNvbnN0cnVjdG9yKHNldHRpbmdzOiBHYW1lU2V0dGluZ3MpIHtcbiAgICB0aGlzLnNldHRpbmdzID0geyAuLi5zZXR0aW5ncyB9O1xuICB9XG5cbiAgcHVibGljIHVubG9jaygpOiB2b2lkIHtcbiAgICBpZiAodGhpcy51bmxvY2tlZCkge1xuICAgICAgaWYgKHRoaXMuY3R4ICYmIHRoaXMuY3R4LnN0YXRlID09PSAnc3VzcGVuZGVkJykge1xuICAgICAgICB2b2lkIHRoaXMuY3R4LnJlc3VtZSgpO1xuICAgICAgfVxuICAgICAgaWYgKHRoaXMuYmdtRWwgJiYgdGhpcy5iZ21FbC5wYXVzZWQgJiYgIXRoaXMuc2V0dGluZ3MubXV0ZWQpIHtcbiAgICAgICAgdm9pZCB0aGlzLmJnbUVsLnBsYXkoKS5jYXRjaCgoKSA9PiB7fSk7XG4gICAgICB9XG4gICAgICByZXR1cm47XG4gICAgfVxuXG4gICAgdHJ5IHtcbiAgICAgIGNvbnN0IEFDID0gd2luZG93LkF1ZGlvQ29udGV4dCB8fCAod2luZG93IGFzIHVua25vd24gYXMgeyB3ZWJraXRBdWRpb0NvbnRleHQ6IHR5cGVvZiBBdWRpb0NvbnRleHQgfSkud2Via2l0QXVkaW9Db250ZXh0O1xuICAgICAgdGhpcy5jdHggPSBuZXcgQUMoKTtcbiAgICAgIHRoaXMubWFzdGVyR2FpbiA9IHRoaXMuY3R4LmNyZWF0ZUdhaW4oKTtcbiAgICAgIHRoaXMuc2Z4R2FpbiA9IHRoaXMuY3R4LmNyZWF0ZUdhaW4oKTtcbiAgICAgIHRoaXMuYW1iR2FpbiA9IHRoaXMuY3R4LmNyZWF0ZUdhaW4oKTtcblxuICAgICAgdGhpcy5zZnhHYWluLmNvbm5lY3QodGhpcy5tYXN0ZXJHYWluKTtcbiAgICAgIHRoaXMuYW1iR2Fpbi5jb25uZWN0KHRoaXMubWFzdGVyR2Fpbik7XG4gICAgICB0aGlzLm1hc3RlckdhaW4uY29ubmVjdCh0aGlzLmN0eC5kZXN0aW5hdGlvbik7XG4gICAgICB0aGlzLnVubG9ja2VkID0gdHJ1ZTtcbiAgICAgIHRoaXMuYXBwbHlTZXR0aW5ncyh0aGlzLnNldHRpbmdzKTtcblxuICAgICAgaWYgKCF0aGlzLmxvYWRpbmdTdGFydGVkKSB7XG4gICAgICAgIHRoaXMubG9hZGluZ1N0YXJ0ZWQgPSB0cnVlO1xuICAgICAgICB2b2lkIHRoaXMucHJlbG9hZEFsbCgpO1xuICAgICAgfVxuXG4gICAgICAvLyBTdGFydCBvcmNoZXN0cmFsIHZhbGxleSBiYWNrZ3JvdW5kIG11c2ljXG4gICAgICB0aGlzLmJnbUVsID0gbmV3IEF1ZGlvKCdhc3NldHMvYXVkaW8vYmdtX3ZhbGxleS5tcDMnKTtcbiAgICAgIHRoaXMuYmdtRWwubG9vcCA9IHRydWU7XG4gICAgICB0aGlzLmJnbUVsLnZvbHVtZSA9IHRoaXMuY29tcHV0ZU11c2ljVm9sKCk7XG4gICAgICB2b2lkIHRoaXMuYmdtRWwucGxheSgpLmNhdGNoKCgpID0+IHt9KTtcbiAgICB9IGNhdGNoIHtcbiAgICAgIC8vIEhlYWRsZXNzIG9yIGF1ZGlvLXJlc3RyaWN0ZWQgZW52aXJvbm1lbnRcbiAgICB9XG4gIH1cblxuICBwcml2YXRlIGFzeW5jIHByZWxvYWRBbGwoKTogUHJvbWlzZTx2b2lkPiB7XG4gICAgaWYgKCF0aGlzLmN0eCkgcmV0dXJuO1xuICAgIGNvbnN0IGVudHJpZXM6IEFycmF5PFtzdHJpbmcsIHN0cmluZ10+ID0gW1xuICAgICAgLi4uT2JqZWN0LmVudHJpZXMoU0ZYX1VSTFMpLFxuICAgICAgWydhbWJfZm9yZXN0JywgJ2Fzc2V0cy9hdWRpby9hbWJfZm9yZXN0LndhdiddLFxuICAgIF07XG5cbiAgICBhd2FpdCBQcm9taXNlLmFsbChcbiAgICAgIGVudHJpZXMubWFwKGFzeW5jIChba2V5LCB1cmxdKSA9PiB7XG4gICAgICAgIHRyeSB7XG4gICAgICAgICAgY29uc3QgcmVzcCA9IGF3YWl0IGZldGNoKHVybCk7XG4gICAgICAgICAgaWYgKCFyZXNwLm9rKSByZXR1cm47XG4gICAgICAgICAgY29uc3QgYXJyID0gYXdhaXQgcmVzcC5hcnJheUJ1ZmZlcigpO1xuICAgICAgICAgIGlmICghdGhpcy5jdHgpIHJldHVybjtcbiAgICAgICAgICBjb25zdCBkZWNvZGVkID0gYXdhaXQgdGhpcy5jdHguZGVjb2RlQXVkaW9EYXRhKGFycik7XG4gICAgICAgICAgdGhpcy5idWZmZXJzLnNldChrZXksIGRlY29kZWQpO1xuICAgICAgICAgIGlmIChrZXkgPT09ICdhbWJfZm9yZXN0Jykge1xuICAgICAgICAgICAgdGhpcy5zdGFydEFtYmllbmNlTG9vcCgpO1xuICAgICAgICAgIH1cbiAgICAgICAgfSBjYXRjaCB7XG4gICAgICAgICAgLy8gSWdub3JlIGluZGl2aWR1YWwgYXVkaW8gbG9hZCBmYWlsdXJlXG4gICAgICAgIH1cbiAgICAgIH0pXG4gICAgKTtcbiAgfVxuXG4gIHByaXZhdGUgc3RhcnRBbWJpZW5jZUxvb3AoKTogdm9pZCB7XG4gICAgaWYgKCF0aGlzLmN0eCB8fCAhdGhpcy5hbWJHYWluIHx8IHRoaXMuYW1iU291cmNlKSByZXR1cm47XG4gICAgY29uc3QgYnVmID0gdGhpcy5idWZmZXJzLmdldCgnYW1iX2ZvcmVzdCcpO1xuICAgIGlmICghYnVmKSByZXR1cm47XG4gICAgY29uc3Qgc3JjID0gdGhpcy5jdHguY3JlYXRlQnVmZmVyU291cmNlKCk7XG4gICAgc3JjLmJ1ZmZlciA9IGJ1ZjtcbiAgICBzcmMubG9vcCA9IHRydWU7XG4gICAgc3JjLmNvbm5lY3QodGhpcy5hbWJHYWluKTtcbiAgICBzcmMuc3RhcnQoMCk7XG4gICAgdGhpcy5hbWJTb3VyY2UgPSBzcmM7XG4gIH1cblxuICBwcml2YXRlIGNvbXB1dGVNdXNpY1ZvbCgpOiBudW1iZXIge1xuICAgIGlmICh0aGlzLnNldHRpbmdzLm11dGVkKSByZXR1cm4gMDtcbiAgICByZXR1cm4gTWF0aC5tYXgoMCwgTWF0aC5taW4oMSwgdGhpcy5zZXR0aW5ncy5tYXN0ZXJWb2x1bWUgKiB0aGlzLnNldHRpbmdzLm11c2ljVm9sdW1lICogMC41NSkpO1xuICB9XG5cbiAgcHVibGljIGFwcGx5U2V0dGluZ3Moc2V0dGluZ3M6IEdhbWVTZXR0aW5ncyk6IHZvaWQge1xuICAgIHRoaXMuc2V0dGluZ3MgPSB7IC4uLnNldHRpbmdzIH07XG4gICAgY29uc3QgbSA9IHNldHRpbmdzLm11dGVkID8gMCA6IHNldHRpbmdzLm1hc3RlclZvbHVtZTtcbiAgICBpZiAodGhpcy5tYXN0ZXJHYWluICYmIHRoaXMuY3R4KSB7XG4gICAgICB0aGlzLm1hc3RlckdhaW4uZ2Fpbi5zZXRUYXJnZXRBdFRpbWUobSwgdGhpcy5jdHguY3VycmVudFRpbWUsIDAuMDQpO1xuICAgIH1cbiAgICBpZiAodGhpcy5zZnhHYWluICYmIHRoaXMuY3R4KSB7XG4gICAgICB0aGlzLnNmeEdhaW4uZ2Fpbi5zZXRUYXJnZXRBdFRpbWUoc2V0dGluZ3Muc2Z4Vm9sdW1lLCB0aGlzLmN0eC5jdXJyZW50VGltZSwgMC4wNCk7XG4gICAgfVxuICAgIGlmICh0aGlzLmFtYkdhaW4gJiYgdGhpcy5jdHgpIHtcbiAgICAgIHRoaXMuYW1iR2Fpbi5nYWluLnNldFRhcmdldEF0VGltZShzZXR0aW5ncy5zZnhWb2x1bWUgKiAwLjQyLCB0aGlzLmN0eC5jdXJyZW50VGltZSwgMC4wNCk7XG4gICAgfVxuICAgIGlmICh0aGlzLmJnbUVsKSB7XG4gICAgICB0aGlzLmJnbUVsLnZvbHVtZSA9IHRoaXMuY29tcHV0ZU11c2ljVm9sKCk7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHBsYXkoa2V5OiBTZnhLZXksIHZvbHVtZSA9IDEuMCwgcGxheWJhY2tSYXRlID0gMS4wKTogdm9pZCB7XG4gICAgaWYgKCF0aGlzLmN0eCB8fCAhdGhpcy5zZnhHYWluIHx8IHRoaXMuc2V0dGluZ3MubXV0ZWQpIHJldHVybjtcbiAgICBjb25zdCBidWYgPSB0aGlzLmJ1ZmZlcnMuZ2V0KGtleSk7XG4gICAgaWYgKCFidWYpIHJldHVybjtcbiAgICB0cnkge1xuICAgICAgY29uc3Qgc3JjID0gdGhpcy5jdHguY3JlYXRlQnVmZmVyU291cmNlKCk7XG4gICAgICBzcmMuYnVmZmVyID0gYnVmO1xuICAgICAgc3JjLnBsYXliYWNrUmF0ZS52YWx1ZSA9IHBsYXliYWNrUmF0ZTtcbiAgICAgIGNvbnN0IGdhaW4gPSB0aGlzLmN0eC5jcmVhdGVHYWluKCk7XG4gICAgICBnYWluLmdhaW4udmFsdWUgPSB2b2x1bWU7XG4gICAgICBzcmMuY29ubmVjdChnYWluKTtcbiAgICAgIGdhaW4uY29ubmVjdCh0aGlzLnNmeEdhaW4pO1xuICAgICAgc3JjLnN0YXJ0KDApO1xuICAgIH0gY2F0Y2gge1xuICAgICAgLy8gSWdub3JlXG4gICAgfVxuICB9XG5cbiAgcHVibGljIHBsYXlGb290c3RlcChib2R5OiBCb2R5U3BlY2llcywgc3ByaW50aW5nOiBib29sZWFuKTogdm9pZCB7XG4gICAgaWYgKGJvZHkgPT09ICdlY2hvJykgcmV0dXJuO1xuICAgIGNvbnN0IGppdHRlciA9IDAuOTIgKyBNYXRoLnJhbmRvbSgpICogMC4xNjtcbiAgICBpZiAoYm9keSA9PT0gJ2ZveCcpIHtcbiAgICAgIHRoaXMucGxheSgnc3RlcF9mb3gnLCBzcHJpbnRpbmcgPyAwLjUyIDogMC4zNiwgaml0dGVyICogKHNwcmludGluZyA/IDEuMTIgOiAxLjApKTtcbiAgICB9IGVsc2UgaWYgKGJvZHkgPT09ICdodW1hbicpIHtcbiAgICAgIHRoaXMucGxheSgnc3RlcF9odW1hbicsIHNwcmludGluZyA/IDAuNjIgOiAwLjQ1LCBqaXR0ZXIpO1xuICAgIH0gZWxzZSBpZiAoYm9keSA9PT0gJ3N0b25lYmFjaycpIHtcbiAgICAgIHRoaXMucGxheSgnc3RlcF9zdG9uZWJhY2snLCBzcHJpbnRpbmcgPyAwLjk1IDogMC43OCwgaml0dGVyICogMC45NSk7XG4gICAgfVxuICB9XG59XG4iLCAiaW1wb3J0ICogYXMgVEhSRUUgZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgR0xURkxvYWRlciB9IGZyb20gJ3RocmVlL2FkZG9ucy9sb2FkZXJzL0dMVEZMb2FkZXIuanMnO1xuaW1wb3J0IHR5cGUgeyBCb2R5Q29uZmlnLCBCb2R5U3BlY2llcyB9IGZyb20gJy4vdHlwZXMnO1xuXG5leHBvcnQgY29uc3QgQk9EWV9DT05GSUdTOiBSZWNvcmQ8Qm9keVNwZWNpZXMsIEJvZHlDb25maWc+ID0ge1xuICBlY2hvOiB7XG4gICAgaWQ6ICdlY2hvJyxcbiAgICBuYW1lOiAnVGhlIEVjaG8nLFxuICAgIHNwZWNpZXNUYWc6ICdTcGlyaXR1YWwgRm9ybScsXG4gICAgbW92ZVNwZWVkOiA3LjIsXG4gICAgc3ByaW50U3BlZWQ6IDExLjIsXG4gICAgYWNjZWw6IDE4LFxuICAgIHR1cm5TcGVlZDogMTIsXG4gICAganVtcFZlbG9jaXR5OiA2LjUsXG4gICAgZ3Jhdml0eTogMTEsXG4gICAgcmFkaXVzOiAwLjQyLFxuICAgIGhlaWdodDogMS40NSxcbiAgICBjYW5GbG9hdDogdHJ1ZSxcbiAgICBjYW1lcmFEaXN0YW5jZTogNC44LFxuICAgIGNhbWVyYU1pbkRpc3Q6IDIuOCxcbiAgICBjYW1lcmFNYXhEaXN0OiA4LjAsXG4gICAgY2FtZXJhSGVpZ2h0OiAxLjUsXG4gICAgY2FtZXJhRm92OiA2MCxcbiAgICBzdGVwSW50ZXJ2YWw6IDAuNSxcbiAgICBhYmlsaXR5TmFtZTogJ1NwaXJpdCBQdWxzZScsXG4gICAgYWJpbGl0eURlc2M6ICdTZW5zZSBuZWFyYnkgbGl2aW5nIHZlc3NlbHMnLFxuICAgIGFiaWxpdHlDb29sZG93bjogMi41LFxuICAgIGljb25Tdmc6IGA8c3ZnIHZpZXdCb3g9XCIwIDAgMzIgMzJcIj48cG9seWdvbiBwb2ludHM9XCIxNiwzIDI1LDE2IDE2LDI5IDcsMTZcIi8+PGNpcmNsZSBjeD1cIjE2XCIgY3k9XCIxNlwiIHI9XCI0XCIgZmlsbD1cImN1cnJlbnRDb2xvclwiLz48L3N2Zz5gLFxuICB9LFxuICBmb3g6IHtcbiAgICBpZDogJ2ZveCcsXG4gICAgbmFtZTogJ1dpbGQgRm94JyxcbiAgICBzcGVjaWVzVGFnOiAnQWdpbGUgQW5pbWFsIFZlc3NlbCcsXG4gICAgbW92ZVNwZWVkOiA4LjYsXG4gICAgc3ByaW50U3BlZWQ6IDEzLjgsXG4gICAgYWNjZWw6IDI2LFxuICAgIHR1cm5TcGVlZDogMTQsXG4gICAganVtcFZlbG9jaXR5OiA5LjgsXG4gICAgZ3Jhdml0eTogMjEsXG4gICAgcmFkaXVzOiAwLjM2LFxuICAgIGhlaWdodDogMC44NSxcbiAgICBjYW5GbG9hdDogZmFsc2UsXG4gICAgY2FtZXJhRGlzdGFuY2U6IDQuNCxcbiAgICBjYW1lcmFNaW5EaXN0OiAyLjYsXG4gICAgY2FtZXJhTWF4RGlzdDogNy41LFxuICAgIGNhbWVyYUhlaWdodDogMS4xNSxcbiAgICBjYW1lcmFGb3Y6IDY0LFxuICAgIHN0ZXBJbnRlcnZhbDogMC4yNCxcbiAgICBhYmlsaXR5TmFtZTogJ1NjZW50IFZpc2lvbiAmIERhc2gnLFxuICAgIGFiaWxpdHlEZXNjOiAnUmV2ZWFsIGhpZGRlbiB0cmFpbHMgJiBsdW5nZSBmb3J3YXJkJyxcbiAgICBhYmlsaXR5Q29vbGRvd246IDIuMixcbiAgICBpY29uU3ZnOiBgPHN2ZyB2aWV3Qm94PVwiMCAwIDMyIDMyXCI+PHBhdGggZD1cIk02IDcgTDEyIDEzIEwyMCAxMyBMMjYgNyBMMjQgMjAgTDE2IDI2IEw4IDIwIFpcIi8+PGNpcmNsZSBjeD1cIjEyXCIgY3k9XCIxOFwiIHI9XCIxLjJcIiBmaWxsPVwiY3VycmVudENvbG9yXCIvPjxjaXJjbGUgY3g9XCIyMFwiIGN5PVwiMThcIiByPVwiMS4yXCIgZmlsbD1cImN1cnJlbnRDb2xvclwiLz48L3N2Zz5gLFxuICB9LFxuICBodW1hbjoge1xuICAgIGlkOiAnaHVtYW4nLFxuICAgIG5hbWU6ICdIdW1hbiBTY291dCcsXG4gICAgc3BlY2llc1RhZzogJ0V4cGxvcmVyIFZlc3NlbCcsXG4gICAgbW92ZVNwZWVkOiA1LjQsXG4gICAgc3ByaW50U3BlZWQ6IDguNixcbiAgICBhY2NlbDogMTYsXG4gICAgdHVyblNwZWVkOiAxMCxcbiAgICBqdW1wVmVsb2NpdHk6IDcuOCxcbiAgICBncmF2aXR5OiAyMCxcbiAgICByYWRpdXM6IDAuNDQsXG4gICAgaGVpZ2h0OiAxLjgsXG4gICAgY2FuRmxvYXQ6IGZhbHNlLFxuICAgIGNhbWVyYURpc3RhbmNlOiA1LjgsXG4gICAgY2FtZXJhTWluRGlzdDogMy40LFxuICAgIGNhbWVyYU1heERpc3Q6IDkuNSxcbiAgICBjYW1lcmFIZWlnaHQ6IDEuNzUsXG4gICAgY2FtZXJhRm92OiA1OCxcbiAgICBzdGVwSW50ZXJ2YWw6IDAuMzgsXG4gICAgYWJpbGl0eU5hbWU6ICdBbmNpZW50IFJlc29uYW5jZScsXG4gICAgYWJpbGl0eURlc2M6ICdPcGVyYXRlIHJ1bmVzLCBzd2l0Y2hlcyAmIG1lY2hhbmlzbXMnLFxuICAgIGFiaWxpdHlDb29sZG93bjogMS4yLFxuICAgIGljb25Tdmc6IGA8c3ZnIHZpZXdCb3g9XCIwIDAgMzIgMzJcIj48Y2lyY2xlIGN4PVwiMTZcIiBjeT1cIjhcIiByPVwiNFwiLz48cGF0aCBkPVwiTTkgMjggTDExIDE2IEwyMSAxNiBMMjMgMjhcIi8+PGxpbmUgeDE9XCIxMVwiIHkxPVwiMThcIiB4Mj1cIjZcIiB5Mj1cIjI0XCIvPjxsaW5lIHgxPVwiMjFcIiB5MT1cIjE4XCIgeDI9XCIyNlwiIHkyPVwiMjRcIi8+PC9zdmc+YCxcbiAgfSxcbiAgc3RvbmViYWNrOiB7XG4gICAgaWQ6ICdzdG9uZWJhY2snLFxuICAgIG5hbWU6ICdBbmNpZW50IFN0b25lYmFjaycsXG4gICAgc3BlY2llc1RhZzogJ015dGhpY2FsIEd1YXJkaWFuIFZlc3NlbCcsXG4gICAgbW92ZVNwZWVkOiAzLjksXG4gICAgc3ByaW50U3BlZWQ6IDUuOCxcbiAgICBhY2NlbDogNy41LFxuICAgIHR1cm5TcGVlZDogNC41LFxuICAgIGp1bXBWZWxvY2l0eTogNS40LFxuICAgIGdyYXZpdHk6IDI0LFxuICAgIHJhZGl1czogMS4wNSxcbiAgICBoZWlnaHQ6IDIuNDUsXG4gICAgY2FuRmxvYXQ6IGZhbHNlLFxuICAgIGNhbWVyYURpc3RhbmNlOiA4LjgsXG4gICAgY2FtZXJhTWluRGlzdDogNS41LFxuICAgIGNhbWVyYU1heERpc3Q6IDEzLjUsXG4gICAgY2FtZXJhSGVpZ2h0OiAyLjU1LFxuICAgIGNhbWVyYUZvdjogNjIsXG4gICAgc3RlcEludGVydmFsOiAwLjU2LFxuICAgIGFiaWxpdHlOYW1lOiAnU2Vpc21pYyBTbWFzaCcsXG4gICAgYWJpbGl0eURlc2M6ICdTaGF0dGVyIGNyYWNrZWQgc3RvbmUgJiBzaGFrZSB0aGUgZWFydGgnLFxuICAgIGFiaWxpdHlDb29sZG93bjogMS44LFxuICAgIGljb25Tdmc6IGA8c3ZnIHZpZXdCb3g9XCIwIDAgMzIgMzJcIj48cG9seWdvbiBwb2ludHM9XCI2LDI0IDksMTAgMTYsNiAyMywxMCAyNiwyNFwiLz48cGF0aCBkPVwiTTEyIDE2IEwxNiAxMiBMMjAgMTYgTDE2IDIxIFpcIiBmaWxsPVwiY3VycmVudENvbG9yXCIvPjwvc3ZnPmAsXG4gIH0sXG59O1xuXG5leHBvcnQgaW50ZXJmYWNlIEhvc3RKb2ludHMge1xuICBib2R5PzogVEhSRUUuT2JqZWN0M0Q7XG4gIGhpcHM/OiBUSFJFRS5PYmplY3QzRDtcbiAgdG9yc28/OiBUSFJFRS5PYmplY3QzRDtcbiAgaGVhZD86IFRIUkVFLk9iamVjdDNEO1xuICB0YWlsPzogVEhSRUUuT2JqZWN0M0Q7XG4gIGVhcl9sPzogVEhSRUUuT2JqZWN0M0Q7XG4gIGVhcl9yPzogVEhSRUUuT2JqZWN0M0Q7XG4gIGxlZ19mbD86IFRIUkVFLk9iamVjdDNEO1xuICBsZWdfZnI/OiBUSFJFRS5PYmplY3QzRDtcbiAgbGVnX2JsPzogVEhSRUUuT2JqZWN0M0Q7XG4gIGxlZ19icj86IFRIUkVFLk9iamVjdDNEO1xuICBhcm1fbD86IFRIUkVFLk9iamVjdDNEO1xuICBhcm1fcj86IFRIUkVFLk9iamVjdDNEO1xuICBsZWdfbD86IFRIUkVFLk9iamVjdDNEO1xuICBsZWdfcj86IFRIUkVFLk9iamVjdDNEO1xuICBleWVfbD86IFRIUkVFLk9iamVjdDNEO1xuICBleWVfcj86IFRIUkVFLk9iamVjdDNEO1xuICBydW5lX3BsYXRlcz86IFRIUkVFLk9iamVjdDNEO1xufVxuXG4vKipcbiAqIFRoZSBFY2hvOiBsdW1pbm91cyBmbG9hdGluZyBzcGlyaXR1YWwgY29uc2Npb3VzbmVzcyB3aXRoIG9yZ2FuaWMgcHVsc2luZyBjb3JlLFxuICogb3JiaXRpbmcgcmluZ3MsIHBvaW50IGxpZ2h0LCBhbmQgc3RyZWFtaW5nIHBhcnRpY2xlIHRyYWlsLlxuICovXG5leHBvcnQgY2xhc3MgRWNob1Zpc3VhbCB7XG4gIHB1YmxpYyByZWFkb25seSBncm91cCA9IG5ldyBUSFJFRS5Hcm91cCgpO1xuICBwcml2YXRlIGNvcmU6IFRIUkVFLk1lc2g7XG4gIHByaXZhdGUgb3V0ZXJTaGVsbDogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSByaW5nMTogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSByaW5nMjogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSBsaWdodDogVEhSRUUuUG9pbnRMaWdodDtcbiAgcHJpdmF0ZSB0cmFpbFBvaW50czogVEhSRUUuUG9pbnRzO1xuICBwcml2YXRlIHRyYWlsUG9zaXRpb25zOiBGbG9hdDMyQXJyYXk7XG4gIHByaXZhdGUgdHJhaWxDb3VudCA9IDI2O1xuICBwcml2YXRlIGhpc3Rvcnk6IFRIUkVFLlZlY3RvcjNbXSA9IFtdO1xuICBwcml2YXRlIHRpbWUgPSAwO1xuXG4gIGNvbnN0cnVjdG9yKHNjZW5lOiBUSFJFRS5TY2VuZSkge1xuICAgIC8vIElubmVyIGdsb3dpbmcgb3JnYW5pYyB3aXNwIGNvcmVcbiAgICBjb25zdCBjb3JlR2VvID0gbmV3IFRIUkVFLkljb3NhaGVkcm9uR2VvbWV0cnkoMC4yOCwgMyk7XG4gICAgY29uc3QgY29yZU1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHhiNmZmZjYsXG4gICAgICBlbWlzc2l2ZTogMHg1ZWYyZGYsXG4gICAgICBlbWlzc2l2ZUludGVuc2l0eTogMi4yLFxuICAgICAgcm91Z2huZXNzOiAwLjE1LFxuICAgICAgbWV0YWxuZXNzOiAwLjEsXG4gICAgfSk7XG4gICAgdGhpcy5jb3JlID0gbmV3IFRIUkVFLk1lc2goY29yZUdlbywgY29yZU1hdCk7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy5jb3JlKTtcblxuICAgIC8vIFNvZnQgdHJhbnNsdWNlbnQgZXRoZXJlYWwgaGFsbyBzaGVsbFxuICAgIGNvbnN0IHNoZWxsR2VvID0gbmV3IFRIUkVFLlNwaGVyZUdlb21ldHJ5KDAuNDgsIDE2LCAxMik7XG4gICAgY29uc3Qgc2hlbGxNYXQgPSBuZXcgVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWwoe1xuICAgICAgY29sb3I6IDB4NjJmN2U0LFxuICAgICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgICBvcGFjaXR5OiAwLjI0LFxuICAgICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICB9KTtcbiAgICB0aGlzLm91dGVyU2hlbGwgPSBuZXcgVEhSRUUuTWVzaChzaGVsbEdlbywgc2hlbGxNYXQpO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMub3V0ZXJTaGVsbCk7XG5cbiAgICAvLyBUd28gZ3JhY2VmdWwgb3JiaXRpbmcgZW5lcmd5IHJpYmJvbnNcbiAgICBjb25zdCByaW5nR2VvID0gbmV3IFRIUkVFLlRvcnVzR2VvbWV0cnkoMC41NiwgMC4wMTgsIDgsIDMyKTtcbiAgICBjb25zdCByaW5nTWF0ID0gbmV3IFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsKHtcbiAgICAgIGNvbG9yOiAweGY3ZTM5YyxcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC42NSxcbiAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgfSk7XG4gICAgdGhpcy5yaW5nMSA9IG5ldyBUSFJFRS5NZXNoKHJpbmdHZW8sIHJpbmdNYXQpO1xuICAgIHRoaXMucmluZzIgPSBuZXcgVEhSRUUuTWVzaChyaW5nR2VvLCByaW5nTWF0LmNsb25lKCkpO1xuICAgIHRoaXMucmluZzIuc2NhbGUuc2V0U2NhbGFyKDAuODIpO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMucmluZzEsIHRoaXMucmluZzIpO1xuXG4gICAgdGhpcy5saWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KDB4NjZmNWUzLCAzLjIsIDEwLCAxLjYpO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMubGlnaHQpO1xuXG4gICAgLy8gUGFydGljbGUgdHJhaWwgaW4gd29ybGQgc3BhY2VcbiAgICB0aGlzLnRyYWlsUG9zaXRpb25zID0gbmV3IEZsb2F0MzJBcnJheSh0aGlzLnRyYWlsQ291bnQgKiAzKTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHRoaXMudHJhaWxDb3VudDsgaSsrKSB7XG4gICAgICB0aGlzLmhpc3RvcnkucHVzaChuZXcgVEhSRUUuVmVjdG9yMygwLCAyLCA0MikpO1xuICAgIH1cbiAgICBjb25zdCB0R2VvID0gbmV3IFRIUkVFLkJ1ZmZlckdlb21ldHJ5KCk7XG4gICAgdEdlby5zZXRBdHRyaWJ1dGUoJ3Bvc2l0aW9uJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZSh0aGlzLnRyYWlsUG9zaXRpb25zLCAzKSk7XG4gICAgY29uc3QgdE1hdCA9IG5ldyBUSFJFRS5Qb2ludHNNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHg4MGZmZWUsXG4gICAgICBzaXplOiAwLjIyLFxuICAgICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgICBvcGFjaXR5OiAwLjcyLFxuICAgICAgYmxlbmRpbmc6IFRIUkVFLkFkZGl0aXZlQmxlbmRpbmcsXG4gICAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICB9KTtcbiAgICB0aGlzLnRyYWlsUG9pbnRzID0gbmV3IFRIUkVFLlBvaW50cyh0R2VvLCB0TWF0KTtcbiAgICB0aGlzLnRyYWlsUG9pbnRzLmZydXN0dW1DdWxsZWQgPSBmYWxzZTtcblxuICAgIHNjZW5lLmFkZCh0aGlzLmdyb3VwKTtcbiAgICBzY2VuZS5hZGQodGhpcy50cmFpbFBvaW50cyk7XG4gIH1cblxuICBwdWJsaWMgc2V0VmlzaWJsZSh2aXNpYmxlOiBib29sZWFuKTogdm9pZCB7XG4gICAgdGhpcy5ncm91cC52aXNpYmxlID0gdmlzaWJsZTtcbiAgICB0aGlzLnRyYWlsUG9pbnRzLnZpc2libGUgPSB2aXNpYmxlO1xuICB9XG5cbiAgcHVibGljIHNuYXBUcmFpbChwb3M6IFRIUkVFLlZlY3RvcjMpOiB2b2lkIHtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHRoaXMudHJhaWxDb3VudDsgaSsrKSB7XG4gICAgICB0aGlzLmhpc3RvcnlbaV0uY29weShwb3MpO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyB1cGRhdGUoZHQ6IG51bWJlciwgd29ybGRQb3M6IFRIUkVFLlZlY3RvcjMsIGludGVuc2l0eSA9IDEuMCk6IHZvaWQge1xuICAgIHRoaXMudGltZSArPSBkdDtcbiAgICB0aGlzLmdyb3VwLnBvc2l0aW9uLmNvcHkod29ybGRQb3MpO1xuICAgIGNvbnN0IGJvYiA9IE1hdGguc2luKHRoaXMudGltZSAqIDMuMSkgKiAwLjExO1xuICAgIHRoaXMuY29yZS5wb3NpdGlvbi55ID0gYm9iO1xuICAgIHRoaXMub3V0ZXJTaGVsbC5wb3NpdGlvbi55ID0gYm9iO1xuICAgIHRoaXMucmluZzEucG9zaXRpb24ueSA9IGJvYjtcbiAgICB0aGlzLnJpbmcyLnBvc2l0aW9uLnkgPSBib2I7XG5cbiAgICBjb25zdCBwdWxzZSA9ICgxLjAgKyBNYXRoLnNpbih0aGlzLnRpbWUgKiA0LjUpICogMC4wOCkgKiBpbnRlbnNpdHk7XG4gICAgdGhpcy5jb3JlLnNjYWxlLnNldFNjYWxhcihwdWxzZSk7XG4gICAgdGhpcy5vdXRlclNoZWxsLnNjYWxlLnNldFNjYWxhcihwdWxzZSAqIDEuMDUpO1xuICAgIHRoaXMucmluZzEucm90YXRpb24uc2V0KHRoaXMudGltZSAqIDEuNCwgdGhpcy50aW1lICogMS45LCAwLjQpO1xuICAgIHRoaXMucmluZzIucm90YXRpb24uc2V0KC10aGlzLnRpbWUgKiAxLjcsIHRoaXMudGltZSAqIDEuMiwgMS4yKTtcbiAgICB0aGlzLmxpZ2h0LmludGVuc2l0eSA9IDMuMiAqIGludGVuc2l0eTtcblxuICAgIC8vIFVwZGF0ZSB0cmFpbGluZyBwYXJ0aWNsZXNcbiAgICBmb3IgKGxldCBpID0gdGhpcy50cmFpbENvdW50IC0gMTsgaSA+IDA7IGktLSkge1xuICAgICAgdGhpcy5oaXN0b3J5W2ldLmxlcnAodGhpcy5oaXN0b3J5W2kgLSAxXSwgTWF0aC5taW4oMSwgZHQgKiAxNikpO1xuICAgIH1cbiAgICB0aGlzLmhpc3RvcnlbMF0uc2V0KHdvcmxkUG9zLngsIHdvcmxkUG9zLnkgKyBib2IsIHdvcmxkUG9zLnopO1xuXG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCB0aGlzLnRyYWlsQ291bnQ7IGkrKykge1xuICAgICAgY29uc3QgcCA9IHRoaXMuaGlzdG9yeVtpXTtcbiAgICAgIGNvbnN0IHN3aXJsID0gKGkgLyB0aGlzLnRyYWlsQ291bnQpICogMC4yMjtcbiAgICAgIHRoaXMudHJhaWxQb3NpdGlvbnNbaSAqIDNdID0gcC54ICsgTWF0aC5zaW4odGhpcy50aW1lICogNCArIGkgKiAwLjcpICogc3dpcmw7XG4gICAgICB0aGlzLnRyYWlsUG9zaXRpb25zW2kgKiAzICsgMV0gPSBwLnkgKyBNYXRoLmNvcyh0aGlzLnRpbWUgKiAzLjUgKyBpICogMC42KSAqIHN3aXJsICogMC41O1xuICAgICAgdGhpcy50cmFpbFBvc2l0aW9uc1tpICogMyArIDJdID0gcC56ICsgTWF0aC5jb3ModGhpcy50aW1lICogNCArIGkgKiAwLjcpICogc3dpcmw7XG4gICAgfVxuICAgIHRoaXMudHJhaWxQb2ludHMuZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbi5uZWVkc1VwZGF0ZSA9IHRydWU7XG4gIH1cbn1cblxuLyoqXG4gKiBMaXZpbmcgaG9zdCBlbnRpdHkgKEZveCwgSHVtYW4gU2NvdXQsIFN0b25lYmFjaywgb3IgZnV0dXJlIHNwZWNpZXMpLlxuICogUGVyc2lzdHMgaW4gdGhlIHdvcmxkIHdoZW4gdW5wb3NzZXNzZWQgYW5kIHJ1bnMgYXV0b25vbW91cyBpZGxlL3BhdHJvbCBBSS5cbiAqL1xuZXhwb3J0IGNsYXNzIEhvc3RFbnRpdHkge1xuICBwdWJsaWMgcmVhZG9ubHkgc3BlY2llczogRXhjbHVkZTxCb2R5U3BlY2llcywgJ2VjaG8nPjtcbiAgcHVibGljIHJlYWRvbmx5IGNvbmZpZzogQm9keUNvbmZpZztcbiAgcHVibGljIHJlYWRvbmx5IHJvb3QgPSBuZXcgVEhSRUUuR3JvdXAoKTtcbiAgcHVibGljIHJlYWRvbmx5IHBvc2l0aW9uID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgcHVibGljIHJlYWRvbmx5IHZlbG9jaXR5ID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgcHVibGljIHlhdyA9IDA7XG4gIHB1YmxpYyBncm91bmRlZCA9IHRydWU7XG4gIHB1YmxpYyBpc1Bvc3Nlc3NlZCA9IGZhbHNlO1xuXG4gIC8vIEFuaW1hdGlvbiBzdGF0ZVxuICBwcml2YXRlIGpvaW50czogSG9zdEpvaW50cyA9IHt9O1xuICBwcml2YXRlIGFuaW1QaGFzZSA9IDA7XG4gIHByaXZhdGUgaWRsZVRpbWUgPSAwO1xuICBwcml2YXRlIGFiaWxpdHlUaW1lciA9IDA7XG4gIHByaXZhdGUgbGFuZFNxdWFzaCA9IDA7XG4gIHByaXZhdGUgZXllR2xvd1RpbWVyID0gMDtcbiAgcHJpdmF0ZSBleWVNYXRlcmlhbHM6IFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsW10gPSBbXTtcblxuICAvLyBUYXJnZXQgc2VsZWN0aW9uIGhhbG8gcmluZyAodmlzaWJsZSB3aGVuIGluIHJhbmdlICYgdGFyZ2V0ZWQpXG4gIHByaXZhdGUgdGFyZ2V0UmluZzogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSBhdXJhTGlnaHQ6IFRIUkVFLlBvaW50TGlnaHQ7XG5cbiAgLy8gQXV0b25vbW91cyBBSSBwYXRyb2wgc3RhdGVcbiAgcHJpdmF0ZSBob21lUG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoKTtcbiAgcHJpdmF0ZSBwYXRyb2xUYXJnZXQgPSBuZXcgVEhSRUUuVmVjdG9yMygpO1xuICBwcml2YXRlIHBhdHJvbFdhaXQgPSAxLjU7XG5cbiAgY29uc3RydWN0b3Ioc3BlY2llczogRXhjbHVkZTxCb2R5U3BlY2llcywgJ2VjaG8nPiwgc3Bhd25Qb3M6IFRIUkVFLlZlY3RvcjMpIHtcbiAgICB0aGlzLnNwZWNpZXMgPSBzcGVjaWVzO1xuICAgIHRoaXMuY29uZmlnID0gQk9EWV9DT05GSUdTW3NwZWNpZXNdO1xuICAgIHRoaXMucG9zaXRpb24uY29weShzcGF3blBvcyk7XG4gICAgdGhpcy5ob21lUG9zLmNvcHkoc3Bhd25Qb3MpO1xuICAgIHRoaXMucGF0cm9sVGFyZ2V0LmNvcHkoc3Bhd25Qb3MpO1xuICAgIHRoaXMucm9vdC5wb3NpdGlvbi5jb3B5KHNwYXduUG9zKTtcblxuICAgIC8vIFN1YnRsZSB0YXJnZXRpbmcgcmluZyB1bmRlciBob3N0IGZlZXRcbiAgICBjb25zdCByaW5nUmFkaXVzID0gdGhpcy5jb25maWcucmFkaXVzICogMS41NSArIDAuMzU7XG4gICAgY29uc3QgcmluZ0dlbyA9IG5ldyBUSFJFRS5SaW5nR2VvbWV0cnkocmluZ1JhZGl1cyAqIDAuODIsIHJpbmdSYWRpdXMsIDMyKTtcbiAgICByaW5nR2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcbiAgICBjb25zdCByaW5nTWF0ID0gbmV3IFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsKHtcbiAgICAgIGNvbG9yOiAweDVlZjJkZixcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC4wLFxuICAgICAgc2lkZTogVEhSRUUuRG91YmxlU2lkZSxcbiAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgfSk7XG4gICAgdGhpcy50YXJnZXRSaW5nID0gbmV3IFRIUkVFLk1lc2gocmluZ0dlbywgcmluZ01hdCk7XG4gICAgdGhpcy50YXJnZXRSaW5nLnBvc2l0aW9uLnkgPSAwLjA4O1xuICAgIHRoaXMucm9vdC5hZGQodGhpcy50YXJnZXRSaW5nKTtcblxuICAgIHRoaXMuYXVyYUxpZ2h0ID0gbmV3IFRIUkVFLlBvaW50TGlnaHQoMHg1ZWYyZGYsIDAsIDcsIDEuOCk7XG4gICAgdGhpcy5hdXJhTGlnaHQucG9zaXRpb24ueSA9IHRoaXMuY29uZmlnLmhlaWdodCAqIDAuNjU7XG4gICAgdGhpcy5yb290LmFkZCh0aGlzLmF1cmFMaWdodCk7XG4gIH1cblxuICBwdWJsaWMgYXN5bmMgbG9hZE1vZGVsKGxvYWRlcjogR0xURkxvYWRlcik6IFByb21pc2U8dm9pZD4ge1xuICAgIGNvbnN0IGZpbGVNYXA6IFJlY29yZDxFeGNsdWRlPEJvZHlTcGVjaWVzLCAnZWNobyc+LCBzdHJpbmc+ID0ge1xuICAgICAgZm94OiAnYXNzZXRzL21vZGVscy9mb3guZ2xiJyxcbiAgICAgIGh1bWFuOiAnYXNzZXRzL21vZGVscy9odW1hbl9zY291dC5nbGInLFxuICAgICAgc3RvbmViYWNrOiAnYXNzZXRzL21vZGVscy9zdG9uZWJhY2suZ2xiJyxcbiAgICB9O1xuICAgIGNvbnN0IGdsdGYgPSBhd2FpdCBsb2FkZXIubG9hZEFzeW5jKGZpbGVNYXBbdGhpcy5zcGVjaWVzXSk7XG4gICAgY29uc3QgbW9kZWwgPSBnbHRmLnNjZW5lO1xuXG4gICAgLy8gR3JvdW5kIHN0cmljdGx5IHRvIHk9MCB2aWEgQm94M1xuICAgIGNvbnN0IGJveCA9IG5ldyBUSFJFRS5Cb3gzKCkuc2V0RnJvbU9iamVjdChtb2RlbCk7XG4gICAgaWYgKE51bWJlci5pc0Zpbml0ZShib3gubWluLnkpKSB7XG4gICAgICBtb2RlbC5wb3NpdGlvbi55IC09IGJveC5taW4ueTtcbiAgICB9XG5cbiAgICBtb2RlbC50cmF2ZXJzZSgoY2hpbGQpID0+IHtcbiAgICAgIGlmICgoY2hpbGQgYXMgVEhSRUUuTWVzaCkuaXNNZXNoKSB7XG4gICAgICAgIGNvbnN0IG1lc2ggPSBjaGlsZCBhcyBUSFJFRS5NZXNoO1xuICAgICAgICBtZXNoLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgICAgICBtZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgICAgICBpZiAobWVzaC5uYW1lID09PSAnZXllX2wnIHx8IG1lc2gubmFtZSA9PT0gJ2V5ZV9yJykge1xuICAgICAgICAgIGlmIChtZXNoLm1hdGVyaWFsICYmIChtZXNoLm1hdGVyaWFsIGFzIFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKS5pc01lc2hTdGFuZGFyZE1hdGVyaWFsKSB7XG4gICAgICAgICAgICBjb25zdCBjbG9uZWQgPSAobWVzaC5tYXRlcmlhbCBhcyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCkuY2xvbmUoKTtcbiAgICAgICAgICAgIG1lc2gubWF0ZXJpYWwgPSBjbG9uZWQ7XG4gICAgICAgICAgICB0aGlzLmV5ZU1hdGVyaWFscy5wdXNoKGNsb25lZCk7XG4gICAgICAgICAgfVxuICAgICAgICB9XG4gICAgICB9XG4gICAgICAvLyBDYXB0dXJlIG5hbWVkIGFydGljdWxhdGVkIGpvaW50c1xuICAgICAgY29uc3QgbmFtZSA9IGNoaWxkLm5hbWUgYXMga2V5b2YgSG9zdEpvaW50cztcbiAgICAgIGlmIChcbiAgICAgICAgbmFtZSA9PT0gJ2JvZHknIHx8IG5hbWUgPT09ICdoaXBzJyB8fCBuYW1lID09PSAndG9yc28nIHx8IG5hbWUgPT09ICdoZWFkJyB8fFxuICAgICAgICBuYW1lID09PSAndGFpbCcgfHwgbmFtZSA9PT0gJ2Vhcl9sJyB8fCBuYW1lID09PSAnZWFyX3InIHx8XG4gICAgICAgIG5hbWUgPT09ICdsZWdfZmwnIHx8IG5hbWUgPT09ICdsZWdfZnInIHx8IG5hbWUgPT09ICdsZWdfYmwnIHx8IG5hbWUgPT09ICdsZWdfYnInIHx8XG4gICAgICAgIG5hbWUgPT09ICdhcm1fbCcgfHwgbmFtZSA9PT0gJ2FybV9yJyB8fCBuYW1lID09PSAnbGVnX2wnIHx8IG5hbWUgPT09ICdsZWdfcicgfHxcbiAgICAgICAgbmFtZSA9PT0gJ2V5ZV9sJyB8fCBuYW1lID09PSAnZXllX3InIHx8IG5hbWUgPT09ICdydW5lX3BsYXRlcydcbiAgICAgICkge1xuICAgICAgICB0aGlzLmpvaW50c1tuYW1lXSA9IGNoaWxkO1xuICAgICAgfVxuICAgIH0pO1xuXG4gICAgdGhpcy5yb290LmFkZChtb2RlbCk7XG4gIH1cblxuICBwdWJsaWMgc2V0SG9tZShwb3M6IFRIUkVFLlZlY3RvcjMpOiB2b2lkIHtcbiAgICB0aGlzLmhvbWVQb3MuY29weShwb3MpO1xuICAgIHRoaXMucGF0cm9sVGFyZ2V0LmNvcHkocG9zKTtcbiAgfVxuXG4gIHB1YmxpYyB0cmlnZ2VyRXllR2xvdyhkdXJhdGlvbiA9IDIuMik6IHZvaWQge1xuICAgIHRoaXMuZXllR2xvd1RpbWVyID0gZHVyYXRpb247XG4gIH1cblxuICBwdWJsaWMgdHJpZ2dlckFiaWxpdHlBbmltKGR1cmF0aW9uID0gMC43NSk6IHZvaWQge1xuICAgIHRoaXMuYWJpbGl0eVRpbWVyID0gZHVyYXRpb247XG4gIH1cblxuICBwdWJsaWMgdHJpZ2dlckxhbmRpbmcoKTogdm9pZCB7XG4gICAgdGhpcy5sYW5kU3F1YXNoID0gMS4wO1xuICB9XG5cbiAgcHVibGljIHNldFRhcmdldGVkKHRhcmdldGVkOiBib29sZWFuLCBkdDogbnVtYmVyKTogdm9pZCB7XG4gICAgY29uc3QgbWF0ID0gdGhpcy50YXJnZXRSaW5nLm1hdGVyaWFsIGFzIFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsO1xuICAgIGNvbnN0IHRhcmdldE9wYWNpdHkgPSB0YXJnZXRlZCA/IDAuNzggOiAwLjA7XG4gICAgbWF0Lm9wYWNpdHkgKz0gKHRhcmdldE9wYWNpdHkgLSBtYXQub3BhY2l0eSkgKiBNYXRoLm1pbigxLCBkdCAqIDEwKTtcbiAgICBpZiAodGFyZ2V0ZWQpIHtcbiAgICAgIHRoaXMudGFyZ2V0UmluZy5yb3RhdGlvbi56ICs9IGR0ICogMS40O1xuICAgICAgY29uc3QgcyA9IDEuMCArIE1hdGguc2luKHRoaXMuaWRsZVRpbWUgKiA1KSAqIDAuMDY7XG4gICAgICB0aGlzLnRhcmdldFJpbmcuc2NhbGUuc2V0U2NhbGFyKHMpO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyB1cGRhdGVBdXRvbm9tb3VzQUkoXG4gICAgZHQ6IG51bWJlcixcbiAgICBnZXRUZXJyYWluSGVpZ2h0OiAoeDogbnVtYmVyLCB6OiBudW1iZXIpID0+IG51bWJlcixcbiAgICByZXNvbHZlQ29sbGlzaW9uOiAocG9zOiBUSFJFRS5WZWN0b3IzLCByOiBudW1iZXIsIGg6IG51bWJlciwgY2FuRmxvYXQ6IGJvb2xlYW4sIGlzRWNobzogYm9vbGVhbikgPT4gdm9pZFxuICApOiB2b2lkIHtcbiAgICBpZiAodGhpcy5pc1Bvc3Nlc3NlZCkgcmV0dXJuO1xuXG4gICAgdGhpcy5wYXRyb2xXYWl0IC09IGR0O1xuICAgIGNvbnN0IGR4ID0gdGhpcy5wYXRyb2xUYXJnZXQueCAtIHRoaXMucG9zaXRpb24ueDtcbiAgICBjb25zdCBkeiA9IHRoaXMucGF0cm9sVGFyZ2V0LnogLSB0aGlzLnBvc2l0aW9uLno7XG4gICAgY29uc3QgZGlzdCA9IE1hdGguaHlwb3QoZHgsIGR6KTtcblxuICAgIGlmIChkaXN0ID4gMC4zNSAmJiB0aGlzLnBhdHJvbFdhaXQgPD0gMCkge1xuICAgICAgY29uc3QgcGF0cm9sU3BlZWQgPSB0aGlzLnNwZWNpZXMgPT09ICdmb3gnID8gMS44IDogdGhpcy5zcGVjaWVzID09PSAnaHVtYW4nID8gMS4xNSA6IDAuNzU7XG4gICAgICBjb25zdCBkaXJYID0gZHggLyBkaXN0O1xuICAgICAgY29uc3QgZGlyWiA9IGR6IC8gZGlzdDtcbiAgICAgIHRoaXMudmVsb2NpdHkueCA9IGRpclggKiBwYXRyb2xTcGVlZDtcbiAgICAgIHRoaXMudmVsb2NpdHkueiA9IGRpclogKiBwYXRyb2xTcGVlZDtcbiAgICAgIHRoaXMucG9zaXRpb24ueCArPSB0aGlzLnZlbG9jaXR5LnggKiBkdDtcbiAgICAgIHRoaXMucG9zaXRpb24ueiArPSB0aGlzLnZlbG9jaXR5LnogKiBkdDtcbiAgICAgIHJlc29sdmVDb2xsaXNpb24odGhpcy5wb3NpdGlvbiwgdGhpcy5jb25maWcucmFkaXVzLCB0aGlzLmNvbmZpZy5oZWlnaHQsIGZhbHNlLCBmYWxzZSk7XG4gICAgICB0aGlzLnBvc2l0aW9uLnkgPSBnZXRUZXJyYWluSGVpZ2h0KHRoaXMucG9zaXRpb24ueCwgdGhpcy5wb3NpdGlvbi56KTtcblxuICAgICAgLy8gRmFjZSBtb3ZlbWVudCBkaXJlY3Rpb24gKC1aIGZvcndhcmQpXG4gICAgICBjb25zdCB0YXJnZXRZYXcgPSBNYXRoLmF0YW4yKC1kaXJYLCAtZGlyWik7XG4gICAgICBsZXQgZGlmZiA9IHRhcmdldFlhdyAtIHRoaXMueWF3O1xuICAgICAgd2hpbGUgKGRpZmYgPiBNYXRoLlBJKSBkaWZmIC09IE1hdGguUEkgKiAyO1xuICAgICAgd2hpbGUgKGRpZmYgPCAtTWF0aC5QSSkgZGlmZiArPSBNYXRoLlBJICogMjtcbiAgICAgIHRoaXMueWF3ICs9IGRpZmYgKiBNYXRoLm1pbigxLCBkdCAqIDUpO1xuICAgIH0gZWxzZSB7XG4gICAgICB0aGlzLnZlbG9jaXR5LnggKj0gMC44NTtcbiAgICAgIHRoaXMudmVsb2NpdHkueiAqPSAwLjg1O1xuICAgICAgdGhpcy5wb3NpdGlvbi55ID0gZ2V0VGVycmFpbkhlaWdodCh0aGlzLnBvc2l0aW9uLngsIHRoaXMucG9zaXRpb24ueik7XG4gICAgICBpZiAodGhpcy5wYXRyb2xXYWl0IDw9IDApIHtcbiAgICAgICAgLy8gUGljayBhIGdlbnRsZSB3YW5kZXIgcG9pbnQgbmVhciBob21lUG9zXG4gICAgICAgIGNvbnN0IHdhbmRlclIgPSB0aGlzLnNwZWNpZXMgPT09ICdmb3gnID8gNC4yIDogdGhpcy5zcGVjaWVzID09PSAnaHVtYW4nID8gMi44IDogMi4yO1xuICAgICAgICBjb25zdCBhbmcgPSBNYXRoLnJhbmRvbSgpICogTWF0aC5QSSAqIDI7XG4gICAgICAgIGNvbnN0IHIgPSAwLjggKyBNYXRoLnJhbmRvbSgpICogd2FuZGVyUjtcbiAgICAgICAgdGhpcy5wYXRyb2xUYXJnZXQuc2V0KFxuICAgICAgICAgIHRoaXMuaG9tZVBvcy54ICsgTWF0aC5jb3MoYW5nKSAqIHIsXG4gICAgICAgICAgdGhpcy5wb3NpdGlvbi55LFxuICAgICAgICAgIHRoaXMuaG9tZVBvcy56ICsgTWF0aC5zaW4oYW5nKSAqIHJcbiAgICAgICAgKTtcbiAgICAgICAgdGhpcy5wYXRyb2xXYWl0ID0gMi40ICsgTWF0aC5yYW5kb20oKSAqIDMuMDtcbiAgICAgIH1cbiAgICB9XG4gIH1cblxuICBwdWJsaWMgdXBkYXRlQW5pbWF0aW9uKGR0OiBudW1iZXIsIGhvcml6b250YWxTcGVlZDogbnVtYmVyLCBzcHJpbnRpbmc6IGJvb2xlYW4pOiB2b2lkIHtcbiAgICB0aGlzLmlkbGVUaW1lICs9IGR0O1xuICAgIHRoaXMucm9vdC5wb3NpdGlvbi5jb3B5KHRoaXMucG9zaXRpb24pO1xuICAgIHRoaXMucm9vdC5yb3RhdGlvbi55ID0gdGhpcy55YXc7XG5cbiAgICBpZiAodGhpcy5hYmlsaXR5VGltZXIgPiAwKSB0aGlzLmFiaWxpdHlUaW1lciA9IE1hdGgubWF4KDAsIHRoaXMuYWJpbGl0eVRpbWVyIC0gZHQpO1xuICAgIGlmICh0aGlzLmxhbmRTcXVhc2ggPiAwKSB0aGlzLmxhbmRTcXVhc2ggPSBNYXRoLm1heCgwLCB0aGlzLmxhbmRTcXVhc2ggLSBkdCAqIDQuNSk7XG5cbiAgICAvLyBFeWUgZ2xvdyAmIHBvc3Nlc3Npb24gYXVyYVxuICAgIGlmICh0aGlzLmV5ZUdsb3dUaW1lciA+IDApIHRoaXMuZXllR2xvd1RpbWVyID0gTWF0aC5tYXgoMCwgdGhpcy5leWVHbG93VGltZXIgLSBkdCk7XG4gICAgY29uc3QgZ2xvd1N0cmVuZ3RoID0gdGhpcy5leWVHbG93VGltZXIgPiAwID8gMy41IDogdGhpcy5pc1Bvc3Nlc3NlZCA/IDEuMTUgOiAwLjE1O1xuICAgIGZvciAoY29uc3QgbWF0IG9mIHRoaXMuZXllTWF0ZXJpYWxzKSB7XG4gICAgICBtYXQuZW1pc3NpdmUuc2V0SGV4KDB4NWVmMmRmKTtcbiAgICAgIG1hdC5lbWlzc2l2ZUludGVuc2l0eSA9IGdsb3dTdHJlbmd0aDtcbiAgICB9XG4gICAgY29uc3QgdGFyZ2V0QXVyYSA9IHRoaXMuZXllR2xvd1RpbWVyID4gMCA/IDQuNSA6IHRoaXMuaXNQb3NzZXNzZWQgPyAwLjkgOiAwLjA7XG4gICAgdGhpcy5hdXJhTGlnaHQuaW50ZW5zaXR5ICs9ICh0YXJnZXRBdXJhIC0gdGhpcy5hdXJhTGlnaHQuaW50ZW5zaXR5KSAqIE1hdGgubWluKDEsIGR0ICogOCk7XG5cbiAgICBjb25zdCBzcGVlZFJhdGlvID0gTWF0aC5taW4oMS40LCBob3Jpem9udGFsU3BlZWQgLyBNYXRoLm1heCgxLCB0aGlzLmNvbmZpZy5tb3ZlU3BlZWQpKTtcbiAgICBjb25zdCBtb3ZpbmcgPSBob3Jpem9udGFsU3BlZWQgPiAwLjI1O1xuICAgIGlmIChtb3ZpbmcpIHtcbiAgICAgIGNvbnN0IGZyZXEgPSB0aGlzLnNwZWNpZXMgPT09ICdmb3gnID8gMTEuNSA6IHRoaXMuc3BlY2llcyA9PT0gJ2h1bWFuJyA/IDguMiA6IDUuMDtcbiAgICAgIHRoaXMuYW5pbVBoYXNlICs9IGR0ICogZnJlcSAqIChzcHJpbnRpbmcgPyAxLjMyIDogTWF0aC5tYXgoMC41NSwgc3BlZWRSYXRpbykpO1xuICAgIH1cblxuICAgIGNvbnN0IHNxdWFzaFkgPSAxLjAgLSBNYXRoLnNpbih0aGlzLmxhbmRTcXVhc2ggKiBNYXRoLlBJKSAqIDAuMTI7XG4gICAgY29uc3Qgc3F1YXNoWFogPSAxLjAgKyBNYXRoLnNpbih0aGlzLmxhbmRTcXVhc2ggKiBNYXRoLlBJKSAqIDAuMDc7XG4gICAgdGhpcy5yb290LnNjYWxlLnNldChzcXVhc2hYWiwgc3F1YXNoWSwgc3F1YXNoWFopO1xuXG4gICAgaWYgKHRoaXMuc3BlY2llcyA9PT0gJ2ZveCcpIHtcbiAgICAgIHRoaXMuYW5pbWF0ZUZveChzcGVlZFJhdGlvLCBtb3ZpbmcpO1xuICAgIH0gZWxzZSBpZiAodGhpcy5zcGVjaWVzID09PSAnaHVtYW4nKSB7XG4gICAgICB0aGlzLmFuaW1hdGVIdW1hbihzcGVlZFJhdGlvLCBtb3ZpbmcpO1xuICAgIH0gZWxzZSBpZiAodGhpcy5zcGVjaWVzID09PSAnc3RvbmViYWNrJykge1xuICAgICAgdGhpcy5hbmltYXRlU3RvbmViYWNrKHNwZWVkUmF0aW8sIG1vdmluZyk7XG4gICAgfVxuICB9XG5cbiAgcHJpdmF0ZSBhbmltYXRlRm94KHNwZWVkUmF0aW86IG51bWJlciwgbW92aW5nOiBib29sZWFuKTogdm9pZCB7XG4gICAgY29uc3QgaiA9IHRoaXMuam9pbnRzO1xuICAgIGNvbnN0IHMgPSBNYXRoLnNpbih0aGlzLmFuaW1QaGFzZSk7XG4gICAgY29uc3QgYyA9IE1hdGguY29zKHRoaXMuYW5pbVBoYXNlKTtcbiAgICBjb25zdCBhbXAgPSBtb3ZpbmcgPyAwLjU4ICogTWF0aC5taW4oMS4yNSwgc3BlZWRSYXRpbykgOiAwO1xuXG4gICAgLy8gUXVhZHJ1cGVkYWwgYm91bmRpbmcvdHJvdHRpbmcgZ2FpdFxuICAgIGlmIChqLmxlZ19mbCkgai5sZWdfZmwucm90YXRpb24ueCA9IHRoaXMuZ3JvdW5kZWQgPyBzICogYW1wIDogLTAuNjU7XG4gICAgaWYgKGoubGVnX2ZyKSBqLmxlZ19mci5yb3RhdGlvbi54ID0gdGhpcy5ncm91bmRlZCA/IC1zICogYW1wIDogLTAuNTU7XG4gICAgaWYgKGoubGVnX2JsKSBqLmxlZ19ibC5yb3RhdGlvbi54ID0gdGhpcy5ncm91bmRlZCA/IC1zICogYW1wIDogMC42NTtcbiAgICBpZiAoai5sZWdfYnIpIGoubGVnX2JyLnJvdGF0aW9uLnggPSB0aGlzLmdyb3VuZGVkID8gcyAqIGFtcCA6IDAuNTU7XG5cbiAgICBpZiAoai5ib2R5KSB7XG4gICAgICBqLmJvZHkucm90YXRpb24ueCA9IG1vdmluZyA/IGMgKiAwLjA4ICogc3BlZWRSYXRpbyA6IE1hdGguc2luKHRoaXMuaWRsZVRpbWUgKiAyLjIpICogMC4wMjtcbiAgICB9XG4gICAgaWYgKGoudGFpbCkge1xuICAgICAgai50YWlsLnJvdGF0aW9uLnkgPSBNYXRoLnNpbih0aGlzLmlkbGVUaW1lICogKG1vdmluZyA/IDkgOiAzLjIpKSAqIChtb3ZpbmcgPyAwLjM1IDogMC4yMik7XG4gICAgICBqLnRhaWwucm90YXRpb24ueCA9IG1vdmluZyA/IC0wLjE1ICsgTWF0aC5jb3ModGhpcy5hbmltUGhhc2UpICogMC4xMiA6IDAuMDU7XG4gICAgfVxuICAgIGlmIChqLmhlYWQpIHtcbiAgICAgIGouaGVhZC5yb3RhdGlvbi55ID0gbW92aW5nID8gMCA6IE1hdGguc2luKHRoaXMuaWRsZVRpbWUgKiAxLjQpICogMC4xNjtcbiAgICAgIGouaGVhZC5yb3RhdGlvbi54ID0gdGhpcy5hYmlsaXR5VGltZXIgPiAwID8gLTAuMjUgOiAwO1xuICAgIH1cbiAgICBpZiAoai5lYXJfbCkgai5lYXJfbC5yb3RhdGlvbi56ID0gTWF0aC5zaW4odGhpcy5pZGxlVGltZSAqIDMuNykgKiAwLjA4O1xuICAgIGlmIChqLmVhcl9yKSBqLmVhcl9yLnJvdGF0aW9uLnogPSAtTWF0aC5zaW4odGhpcy5pZGxlVGltZSAqIDMuNyArIDAuNykgKiAwLjA4O1xuICB9XG5cbiAgcHJpdmF0ZSBhbmltYXRlSHVtYW4oc3BlZWRSYXRpbzogbnVtYmVyLCBtb3Zpbmc6IGJvb2xlYW4pOiB2b2lkIHtcbiAgICBjb25zdCBqID0gdGhpcy5qb2ludHM7XG4gICAgY29uc3QgcyA9IE1hdGguc2luKHRoaXMuYW5pbVBoYXNlKTtcbiAgICBjb25zdCBhbXAgPSBtb3ZpbmcgPyAwLjU1ICogTWF0aC5taW4oMS4yNSwgc3BlZWRSYXRpbykgOiAwO1xuXG4gICAgaWYgKGoubGVnX2wpIGoubGVnX2wucm90YXRpb24ueCA9IHRoaXMuZ3JvdW5kZWQgPyBzICogYW1wIDogLTAuMzU7XG4gICAgaWYgKGoubGVnX3IpIGoubGVnX3Iucm90YXRpb24ueCA9IHRoaXMuZ3JvdW5kZWQgPyAtcyAqIGFtcCA6IDAuMjU7XG5cbiAgICBpZiAodGhpcy5hYmlsaXR5VGltZXIgPiAwKSB7XG4gICAgICAvLyBSZWFjaGluZyBmb3J3YXJkIHRvIGNoYW5uZWwgYW5jaWVudCBydW5lIG1lY2hhbmlzbVxuICAgICAgY29uc3QgcmVhY2ggPSBNYXRoLnNpbigodGhpcy5hYmlsaXR5VGltZXIgLyAwLjc1KSAqIE1hdGguUEkpO1xuICAgICAgaWYgKGouYXJtX3IpIGouYXJtX3Iucm90YXRpb24ueCA9IC0xLjM1ICogcmVhY2g7XG4gICAgICBpZiAoai5hcm1fbCkgai5hcm1fbC5yb3RhdGlvbi54ID0gLTAuNjUgKiByZWFjaDtcbiAgICB9IGVsc2Uge1xuICAgICAgaWYgKGouYXJtX2wpIGouYXJtX2wucm90YXRpb24ueCA9IHRoaXMuZ3JvdW5kZWQgPyAtcyAqIGFtcCAqIDAuODUgOiAtMC41NTtcbiAgICAgIGlmIChqLmFybV9yKSBqLmFybV9yLnJvdGF0aW9uLnggPSB0aGlzLmdyb3VuZGVkID8gcyAqIGFtcCAqIDAuODUgOiAtMC40NTtcbiAgICB9XG5cbiAgICBpZiAoai50b3Jzbykge1xuICAgICAgai50b3Jzby5yb3RhdGlvbi54ID0gbW92aW5nID8gMC4wOCAqIHNwZWVkUmF0aW8gOiBNYXRoLnNpbih0aGlzLmlkbGVUaW1lICogMi4wKSAqIDAuMDE1O1xuICAgIH1cbiAgICBpZiAoai5oZWFkKSB7XG4gICAgICBqLmhlYWQucm90YXRpb24ueSA9IG1vdmluZyA/IDAgOiBNYXRoLnNpbih0aGlzLmlkbGVUaW1lICogMS4xKSAqIDAuMTI7XG4gICAgfVxuICB9XG5cbiAgcHJpdmF0ZSBhbmltYXRlU3RvbmViYWNrKHNwZWVkUmF0aW86IG51bWJlciwgbW92aW5nOiBib29sZWFuKTogdm9pZCB7XG4gICAgY29uc3QgaiA9IHRoaXMuam9pbnRzO1xuICAgIGNvbnN0IHMgPSBNYXRoLnNpbih0aGlzLmFuaW1QaGFzZSk7XG4gICAgY29uc3QgYW1wID0gbW92aW5nID8gMC40MiAqIE1hdGgubWluKDEuMiwgc3BlZWRSYXRpbykgOiAwO1xuXG4gICAgaWYgKHRoaXMuYWJpbGl0eVRpbWVyID4gMCkge1xuICAgICAgLy8gUmVhciB1cCB0aGVuIHNsYW0gZmlzdHMgaW50byB0aGUgZ3JvdW5kIVxuICAgICAgY29uc3QgcCA9IDEuMCAtIHRoaXMuYWJpbGl0eVRpbWVyIC8gMC44NTtcbiAgICAgIGNvbnN0IHNsYW0gPSBwIDwgMC40NSA/IC0ocCAvIDAuNDUpICogMS4yNSA6IC0xLjI1ICsgKChwIC0gMC40NSkgLyAwLjU1KSAqIDEuNzU7XG4gICAgICBpZiAoai5hcm1fbCkgai5hcm1fbC5yb3RhdGlvbi54ID0gc2xhbTtcbiAgICAgIGlmIChqLmFybV9yKSBqLmFybV9yLnJvdGF0aW9uLnggPSBzbGFtO1xuICAgICAgaWYgKGouYm9keSkgai5ib2R5LnJvdGF0aW9uLnggPSBwIDwgMC40NSA/IC0wLjI1ICogKHAgLyAwLjQ1KSA6IDAuMjIgKiAoKHAgLSAwLjQ1KSAvIDAuNTUpO1xuICAgIH0gZWxzZSB7XG4gICAgICBpZiAoai5hcm1fbCkgai5hcm1fbC5yb3RhdGlvbi54ID0gcyAqIGFtcDtcbiAgICAgIGlmIChqLmFybV9yKSBqLmFybV9yLnJvdGF0aW9uLnggPSAtcyAqIGFtcDtcbiAgICAgIGlmIChqLmxlZ19sKSBqLmxlZ19sLnJvdGF0aW9uLnggPSAtcyAqIGFtcCAqIDAuODU7XG4gICAgICBpZiAoai5sZWdfcikgai5sZWdfci5yb3RhdGlvbi54ID0gcyAqIGFtcCAqIDAuODU7XG4gICAgICBpZiAoai5ib2R5KSB7XG4gICAgICAgIGouYm9keS5yb3RhdGlvbi56ID0gbW92aW5nID8gcyAqIDAuMDYgOiAwO1xuICAgICAgICBqLmJvZHkucm90YXRpb24ueCA9IE1hdGguc2luKHRoaXMuaWRsZVRpbWUgKiAxLjUpICogMC4wMjU7XG4gICAgICB9XG4gICAgfVxuICAgIGlmIChqLmhlYWQpIHtcbiAgICAgIGouaGVhZC5yb3RhdGlvbi55ID0gbW92aW5nID8gMCA6IE1hdGguc2luKHRoaXMuaWRsZVRpbWUgKiAwLjkpICogMC4xMDtcbiAgICB9XG4gIH1cbn1cbiIsICJpbXBvcnQgdHlwZSB7IEJvZHlTcGVjaWVzLCBHYW1lU2V0dGluZ3MsIE1pc3Npb25TdGFnZSwgU2F2ZURhdGEgfSBmcm9tICcuL3R5cGVzJztcblxuY29uc3QgU0FWRV9LRVkgPSAndmVzc2VsX3NhdmVfdjEnO1xuY29uc3QgU0VUVElOR1NfS0VZID0gJ3Zlc3NlbF9zZXR0aW5nc192MSc7XG5cbmNvbnN0IG1lbVN0b3JlID0gbmV3IE1hcDxzdHJpbmcsIHVua25vd24+KCk7XG5cbmV4cG9ydCBjb25zdCBERUZBVUxUX1NFVFRJTkdTOiBHYW1lU2V0dGluZ3MgPSB7XG4gIG1hc3RlclZvbHVtZTogMC44NSxcbiAgbXVzaWNWb2x1bWU6IDAuNTUsXG4gIHNmeFZvbHVtZTogMC44NSxcbiAgc2Vuc2l0aXZpdHk6IDEuMCxcbiAgaW52ZXJ0WTogZmFsc2UsXG4gIG11dGVkOiBmYWxzZSxcbn07XG5cbmV4cG9ydCBjb25zdCBERUZBVUxUX1BPU0lUSU9OUzogUmVjb3JkPEJvZHlTcGVjaWVzLCB7IHg6IG51bWJlcjsgeTogbnVtYmVyOyB6OiBudW1iZXIgfT4gPSB7XG4gIGVjaG86IHsgeDogMCwgeTogMS44LCB6OiA0MiB9LFxuICBmb3g6IHsgeDogMi41LCB5OiAwLCB6OiAyNSB9LFxuICBodW1hbjogeyB4OiAxNCwgeTogMCwgejogLTE1IH0sXG4gIHN0b25lYmFjazogeyB4OiAtMywgeTogMCwgejogLTM4IH0sXG59O1xuXG5leHBvcnQgZnVuY3Rpb24gY3JlYXRlRGVmYXVsdFNhdmUoKTogU2F2ZURhdGEge1xuICByZXR1cm4ge1xuICAgIHNjaGVtYVZlcnNpb246IDEsXG4gICAgc3RhZ2U6IDEsXG4gICAgYWN0aXZlQm9keTogJ2VjaG8nLFxuICAgIGdhdGVPcGVuOiBmYWxzZSxcbiAgICB3YWxsU2hhdHRlcmVkOiBmYWxzZSxcbiAgICBmb3hQYXNzZWRUdW5uZWw6IGZhbHNlLFxuICAgIGVsYXBzZWRUaW1lOiAwLFxuICAgIHBvc3Nlc3Npb25zQ291bnQ6IDAsXG4gICAgcG9zaXRpb25zOiB7XG4gICAgICBlY2hvOiB7IC4uLkRFRkFVTFRfUE9TSVRJT05TLmVjaG8gfSxcbiAgICAgIGZveDogeyAuLi5ERUZBVUxUX1BPU0lUSU9OUy5mb3ggfSxcbiAgICAgIGh1bWFuOiB7IC4uLkRFRkFVTFRfUE9TSVRJT05TLmh1bWFuIH0sXG4gICAgICBzdG9uZWJhY2s6IHsgLi4uREVGQVVMVF9QT1NJVElPTlMuc3RvbmViYWNrIH0sXG4gICAgfSxcbiAgfTtcbn1cblxuYXN5bmMgZnVuY3Rpb24gc3RvcmFnZUdldDxUPihrZXk6IHN0cmluZyk6IFByb21pc2U8VCB8IG51bGw+IHtcbiAgY29uc3QgcGYgPSB3aW5kb3cucGlsbG93Zm9ydD8uc3RvcmFnZTtcbiAgaWYgKHBmKSB7XG4gICAgdHJ5IHtcbiAgICAgIGNvbnN0IHZhbCA9IGF3YWl0IFByb21pc2UucmFjZShbXG4gICAgICAgIHBmLmdldDxUPihrZXksIHVuZGVmaW5lZCksXG4gICAgICAgIG5ldyBQcm9taXNlPG51bGw+KChyZXNvbHZlKSA9PiBzZXRUaW1lb3V0KCgpID0+IHJlc29sdmUobnVsbCksIDkwMCkpLFxuICAgICAgXSk7XG4gICAgICByZXR1cm4gdmFsID8/IG51bGw7XG4gICAgfSBjYXRjaCB7XG4gICAgICByZXR1cm4gbnVsbDtcbiAgICB9XG4gIH1cbiAgdHJ5IHtcbiAgICBjb25zdCByYXcgPSB3aW5kb3cubG9jYWxTdG9yYWdlLmdldEl0ZW0oa2V5KTtcbiAgICBpZiAocmF3KSByZXR1cm4gSlNPTi5wYXJzZShyYXcpIGFzIFQ7XG4gIH0gY2F0Y2gge1xuICAgIC8vIFNhbmRib3hlZCBpZnJhbWUgZmFsbGJhY2tcbiAgfVxuICByZXR1cm4gKG1lbVN0b3JlLmdldChrZXkpIGFzIFQgfCB1bmRlZmluZWQpID8/IG51bGw7XG59XG5cbmFzeW5jIGZ1bmN0aW9uIHN0b3JhZ2VTZXQ8VD4oa2V5OiBzdHJpbmcsIHZhbHVlOiBUKTogUHJvbWlzZTx2b2lkPiB7XG4gIG1lbVN0b3JlLnNldChrZXksIHZhbHVlKTtcbiAgY29uc3QgcGYgPSB3aW5kb3cucGlsbG93Zm9ydD8uc3RvcmFnZTtcbiAgaWYgKHBmKSB7XG4gICAgdHJ5IHtcbiAgICAgIGF3YWl0IHBmLnNldChrZXksIHZhbHVlKTtcbiAgICAgIHJldHVybjtcbiAgICB9IGNhdGNoIHtcbiAgICAgIHJldHVybjtcbiAgICB9XG4gIH1cbiAgdHJ5IHtcbiAgICB3aW5kb3cubG9jYWxTdG9yYWdlLnNldEl0ZW0oa2V5LCBKU09OLnN0cmluZ2lmeSh2YWx1ZSkpO1xuICB9IGNhdGNoIHtcbiAgICAvLyBJZ25vcmUgaW4gc2FuZGJveGVkIGlmcmFtZVxuICB9XG59XG5cbmFzeW5jIGZ1bmN0aW9uIHN0b3JhZ2VEZWxldGUoa2V5OiBzdHJpbmcpOiBQcm9taXNlPHZvaWQ+IHtcbiAgbWVtU3RvcmUuZGVsZXRlKGtleSk7XG4gIGNvbnN0IHBmID0gd2luZG93LnBpbGxvd2ZvcnQ/LnN0b3JhZ2U7XG4gIGlmIChwZikge1xuICAgIHRyeSB7XG4gICAgICBhd2FpdCBwZi5kZWxldGUoa2V5KTtcbiAgICAgIHJldHVybjtcbiAgICB9IGNhdGNoIHtcbiAgICAgIHJldHVybjtcbiAgICB9XG4gIH1cbiAgdHJ5IHtcbiAgICB3aW5kb3cubG9jYWxTdG9yYWdlLnJlbW92ZUl0ZW0oa2V5KTtcbiAgfSBjYXRjaCB7XG4gICAgLy8gSWdub3JlXG4gIH1cbn1cblxuZXhwb3J0IGFzeW5jIGZ1bmN0aW9uIGxvYWRTZXR0aW5ncygpOiBQcm9taXNlPEdhbWVTZXR0aW5ncz4ge1xuICBjb25zdCByYXcgPSBhd2FpdCBzdG9yYWdlR2V0PFBhcnRpYWw8R2FtZVNldHRpbmdzPj4oU0VUVElOR1NfS0VZKTtcbiAgaWYgKCFyYXcgfHwgdHlwZW9mIHJhdyAhPT0gJ29iamVjdCcpIHJldHVybiB7IC4uLkRFRkFVTFRfU0VUVElOR1MgfTtcbiAgcmV0dXJuIHtcbiAgICBtYXN0ZXJWb2x1bWU6IE51bWJlci5pc0Zpbml0ZShyYXcubWFzdGVyVm9sdW1lKSA/IE51bWJlcihyYXcubWFzdGVyVm9sdW1lKSA6IERFRkFVTFRfU0VUVElOR1MubWFzdGVyVm9sdW1lLFxuICAgIG11c2ljVm9sdW1lOiBOdW1iZXIuaXNGaW5pdGUocmF3Lm11c2ljVm9sdW1lKSA/IE51bWJlcihyYXcubXVzaWNWb2x1bWUpIDogREVGQVVMVF9TRVRUSU5HUy5tdXNpY1ZvbHVtZSxcbiAgICBzZnhWb2x1bWU6IE51bWJlci5pc0Zpbml0ZShyYXcuc2Z4Vm9sdW1lKSA/IE51bWJlcihyYXcuc2Z4Vm9sdW1lKSA6IERFRkFVTFRfU0VUVElOR1Muc2Z4Vm9sdW1lLFxuICAgIHNlbnNpdGl2aXR5OiBOdW1iZXIuaXNGaW5pdGUocmF3LnNlbnNpdGl2aXR5KSA/IE51bWJlcihyYXcuc2Vuc2l0aXZpdHkpIDogREVGQVVMVF9TRVRUSU5HUy5zZW5zaXRpdml0eSxcbiAgICBpbnZlcnRZOiBCb29sZWFuKHJhdy5pbnZlcnRZKSxcbiAgICBtdXRlZDogQm9vbGVhbihyYXcubXV0ZWQpLFxuICB9O1xufVxuXG5leHBvcnQgYXN5bmMgZnVuY3Rpb24gc2F2ZVNldHRpbmdzKHNldHRpbmdzOiBHYW1lU2V0dGluZ3MpOiBQcm9taXNlPHZvaWQ+IHtcbiAgYXdhaXQgc3RvcmFnZVNldChTRVRUSU5HU19LRVksIHNldHRpbmdzKTtcbn1cblxuZXhwb3J0IGFzeW5jIGZ1bmN0aW9uIGxvYWRTYXZlKCk6IFByb21pc2U8U2F2ZURhdGEgfCBudWxsPiB7XG4gIGNvbnN0IHJhdyA9IGF3YWl0IHN0b3JhZ2VHZXQ8UGFydGlhbDxTYXZlRGF0YT4+KFNBVkVfS0VZKTtcbiAgaWYgKCFyYXcgfHwgdHlwZW9mIHJhdyAhPT0gJ29iamVjdCcpIHJldHVybiBudWxsO1xuICBjb25zdCBkZWYgPSBjcmVhdGVEZWZhdWx0U2F2ZSgpO1xuICBjb25zdCBzdGFnZU51bSA9IE51bWJlcihyYXcuc3RhZ2UpO1xuICBjb25zdCBzdGFnZTogTWlzc2lvblN0YWdlID1cbiAgICBzdGFnZU51bSA+PSAxICYmIHN0YWdlTnVtIDw9IDQgPyAoc3RhZ2VOdW0gYXMgTWlzc2lvblN0YWdlKSA6IDE7XG4gIGNvbnN0IGFjdGl2ZUJvZHk6IEJvZHlTcGVjaWVzID1cbiAgICByYXcuYWN0aXZlQm9keSA9PT0gJ2VjaG8nIHx8IHJhdy5hY3RpdmVCb2R5ID09PSAnZm94JyB8fCByYXcuYWN0aXZlQm9keSA9PT0gJ2h1bWFuJyB8fCByYXcuYWN0aXZlQm9keSA9PT0gJ3N0b25lYmFjaydcbiAgICAgID8gcmF3LmFjdGl2ZUJvZHlcbiAgICAgIDogJ2VjaG8nO1xuXG4gIGNvbnN0IHBvcyA9IHJhdy5wb3NpdGlvbnMgPz8gKHt9IGFzIFNhdmVEYXRhWydwb3NpdGlvbnMnXSk7XG4gIGNvbnN0IHNhZmVQb3MgPSAoc3BlY2llczogQm9keVNwZWNpZXMpID0+IHtcbiAgICBjb25zdCBwID0gcG9zW3NwZWNpZXNdO1xuICAgIGNvbnN0IGQgPSBERUZBVUxUX1BPU0lUSU9OU1tzcGVjaWVzXTtcbiAgICByZXR1cm4ge1xuICAgICAgeDogcCAmJiBOdW1iZXIuaXNGaW5pdGUocC54KSA/IHAueCA6IGQueCxcbiAgICAgIHk6IHAgJiYgTnVtYmVyLmlzRmluaXRlKHAueSkgPyBwLnkgOiBkLnksXG4gICAgICB6OiBwICYmIE51bWJlci5pc0Zpbml0ZShwLnopID8gcC56IDogZC56LFxuICAgIH07XG4gIH07XG5cbiAgcmV0dXJuIHtcbiAgICAuLi5kZWYsXG4gICAgc3RhZ2UsXG4gICAgYWN0aXZlQm9keSxcbiAgICBnYXRlT3BlbjogQm9vbGVhbihyYXcuZ2F0ZU9wZW4pLFxuICAgIHdhbGxTaGF0dGVyZWQ6IEJvb2xlYW4ocmF3LndhbGxTaGF0dGVyZWQpLFxuICAgIGZveFBhc3NlZFR1bm5lbDogQm9vbGVhbihyYXcuZm94UGFzc2VkVHVubmVsKSxcbiAgICBlbGFwc2VkVGltZTogTnVtYmVyLmlzRmluaXRlKHJhdy5lbGFwc2VkVGltZSkgPyBOdW1iZXIocmF3LmVsYXBzZWRUaW1lKSA6IDAsXG4gICAgcG9zc2Vzc2lvbnNDb3VudDogTnVtYmVyLmlzRmluaXRlKHJhdy5wb3NzZXNzaW9uc0NvdW50KSA/IE51bWJlcihyYXcucG9zc2Vzc2lvbnNDb3VudCkgOiAwLFxuICAgIHBvc2l0aW9uczoge1xuICAgICAgZWNobzogc2FmZVBvcygnZWNobycpLFxuICAgICAgZm94OiBzYWZlUG9zKCdmb3gnKSxcbiAgICAgIGh1bWFuOiBzYWZlUG9zKCdodW1hbicpLFxuICAgICAgc3RvbmViYWNrOiBzYWZlUG9zKCdzdG9uZWJhY2snKSxcbiAgICB9LFxuICB9O1xufVxuXG5leHBvcnQgYXN5bmMgZnVuY3Rpb24gd3JpdGVTYXZlKGRhdGE6IFNhdmVEYXRhKTogUHJvbWlzZTx2b2lkPiB7XG4gIGF3YWl0IHN0b3JhZ2VTZXQoU0FWRV9LRVksIGRhdGEpO1xufVxuXG5leHBvcnQgYXN5bmMgZnVuY3Rpb24gY2xlYXJTYXZlKCk6IFByb21pc2U8dm9pZD4ge1xuICBhd2FpdCBzdG9yYWdlRGVsZXRlKFNBVkVfS0VZKTtcbn1cblxuZXhwb3J0IGZ1bmN0aW9uIHJlZ2lzdGVyQXV0b1NhdmUoZ2V0U25hcHNob3Q6ICgpID0+IFNhdmVEYXRhIHwgbnVsbCk6ICgpID0+IHZvaWQge1xuICBjb25zdCBwZiA9IHdpbmRvdy5waWxsb3dmb3J0Py5zdG9yYWdlO1xuICBpZiAocGY/Lm9uQXV0b1NhdmUpIHtcbiAgICByZXR1cm4gcGYub25BdXRvU2F2ZShcbiAgICAgICgpID0+IHtcbiAgICAgICAgY29uc3Qgc25hcCA9IGdldFNuYXBzaG90KCk7XG4gICAgICAgIGlmICghc25hcCkgcmV0dXJuO1xuICAgICAgICByZXR1cm4geyBbU0FWRV9LRVldOiBzbmFwIH07XG4gICAgICB9LFxuICAgICAgeyBpbnRlcnZhbE1zOiAxMjAwMCB9XG4gICAgKTtcbiAgfVxuICByZXR1cm4gKCkgPT4ge307XG59XG5cbmV4cG9ydCBmdW5jdGlvbiBzZXRUb3VjaEdhbWVwYWRDb250cm9scyhcbiAgYWN0aXZlOiBib29sZWFuLFxuICBvbkxvb2s/OiAoZHg6IG51bWJlciwgZHk6IG51bWJlcikgPT4gdm9pZFxuKTogdm9pZCB7XG4gIGlmICghYWN0aXZlKSB7XG4gICAgd2luZG93LnBpbGxvd2ZvcnQ/LmdhbWVwYWQ/LnNldENvbnRyb2xzKG51bGwpO1xuICAgIHJldHVybjtcbiAgfVxuICB3aW5kb3cucGlsbG93Zm9ydD8uZ2FtZXBhZD8uc2V0Q29udHJvbHMoe1xuICAgIGRwYWQ6ICd3YXNkJyxcbiAgICBhOiB7IGxhYmVsOiAnSnVtcCcsIGtleTogJ1NwYWNlJyB9LFxuICAgIGI6IHsgbGFiZWw6ICdQb3NzZXNzJywga2V5OiAnRScgfSxcbiAgICB4OiB7IGxhYmVsOiAnQWJpbGl0eScsIGtleTogJ0YnIH0sXG4gICAgeTogeyBsYWJlbDogJ0V4aXQnLCBrZXk6ICdRJyB9LFxuICAgIGxvb2s6IG9uTG9vayxcbiAgICB6b29tOiB0cnVlLFxuICB9KTtcbn1cbiIsICJpbXBvcnQgeyBCT0RZX0NPTkZJR1MgfSBmcm9tICcuL2JvZGllcyc7XG5pbXBvcnQgdHlwZSB7IEJvZHlTcGVjaWVzLCBHYW1lU2NyZWVuLCBHYW1lU2V0dGluZ3MsIE1pc3Npb25TdGFnZSB9IGZyb20gJy4vdHlwZXMnO1xuXG5leHBvcnQgaW50ZXJmYWNlIFVJSGFuZGxlcnMge1xuICBvbk5ld0dhbWU6ICgpID0+IHZvaWQ7XG4gIG9uQ29udGludWU6ICgpID0+IHZvaWQ7XG4gIG9uUmVzdW1lOiAoKSA9PiB2b2lkO1xuICBvblJlc3RhcnQ6ICgpID0+IHZvaWQ7XG4gIG9uTWFpbk1lbnU6ICgpID0+IHZvaWQ7XG4gIG9uUGF1c2VDbGljazogKCkgPT4gdm9pZDtcbiAgb25NdXRlVG9nZ2xlOiAoKSA9PiB2b2lkO1xuICBvblNldHRpbmdzQ2hhbmdlOiAoc2V0dGluZ3M6IEdhbWVTZXR0aW5ncykgPT4gdm9pZDtcbn1cblxuY29uc3QgU1RBR0VfSU5GTzogUmVjb3JkPE1pc3Npb25TdGFnZSwgeyB0YWc6IHN0cmluZzsgdGV4dDogc3RyaW5nIH0+ID0ge1xuICAxOiB7IHRhZzogJ1N0YWdlIEknLCB0ZXh0OiAnUG9zc2VzcyB0aGUgV2lsZCBGb3ggW0VdLCB1c2UgU2NlbnQgVmlzaW9uIFtGXSwgYW5kIHNsaXAgdGhyb3VnaCB0aGUgbG93IHJvY2t5IGJ1cnJvdy4nIH0sXG4gIDI6IHsgdGFnOiAnU3RhZ2UgSUknLCB0ZXh0OiAnUG9zc2VzcyB0aGUgSHVtYW4gU2NvdXQgW0VdIGluIHRoZSBydWlucyBhbmQgYWN0aXZhdGUgdGhlIEFuY2llbnQgUnVuZSBbRl0gdG8gb3BlbiB0aGUgZ2F0ZS4nIH0sXG4gIDM6IHsgdGFnOiAnU3RhZ2UgSUlJJywgdGV4dDogJ0Nyb3NzIHRoZSBicmlkZ2UsIHBvc3Nlc3MgdGhlIFN0b25lYmFjayBbRV0sIGFuZCBzbWFzaCB0aGUgQ3JhY2tlZCBTdG9uZSBXYWxsIFtGXS4nIH0sXG4gIDQ6IHsgdGFnOiAnU3RhZ2UgSVYnLCB0ZXh0OiAnRW50ZXIgdGhlIFNhbmN0dWFyeSBvZiBFY2hvZXMgYW5kIGF3YWtlbiB0aGUgQW5jaWVudCBBbHRhciBbRl0uJyB9LFxuICA1OiB7IHRhZzogJ0F3YWtlbmVkJywgdGV4dDogJ1RoZSBGaXJzdCBBd2FrZW5pbmcgaXMgY29tcGxldGUuJyB9LFxufTtcblxuY29uc3QgQ09NUEFTU19QT0lOVFM6IEFycmF5PHsgbGFiZWw6IHN0cmluZzsgYW5nbGU6IG51bWJlcjsgY2FyZGluYWw6IGJvb2xlYW4gfT4gPSBbXG4gIHsgbGFiZWw6ICdOJywgYW5nbGU6IDAsIGNhcmRpbmFsOiB0cnVlIH0sXG4gIHsgbGFiZWw6ICdORScsIGFuZ2xlOiBNYXRoLlBJICogMC4yNSwgY2FyZGluYWw6IGZhbHNlIH0sXG4gIHsgbGFiZWw6ICdFJywgYW5nbGU6IE1hdGguUEkgKiAwLjUsIGNhcmRpbmFsOiB0cnVlIH0sXG4gIHsgbGFiZWw6ICdTRScsIGFuZ2xlOiBNYXRoLlBJICogMC43NSwgY2FyZGluYWw6IGZhbHNlIH0sXG4gIHsgbGFiZWw6ICdTJywgYW5nbGU6IE1hdGguUEksIGNhcmRpbmFsOiB0cnVlIH0sXG4gIHsgbGFiZWw6ICdTVycsIGFuZ2xlOiAtTWF0aC5QSSAqIDAuNzUsIGNhcmRpbmFsOiBmYWxzZSB9LFxuICB7IGxhYmVsOiAnVycsIGFuZ2xlOiAtTWF0aC5QSSAqIDAuNSwgY2FyZGluYWw6IHRydWUgfSxcbiAgeyBsYWJlbDogJ05XJywgYW5nbGU6IC1NYXRoLlBJICogMC4yNSwgY2FyZGluYWw6IGZhbHNlIH0sXG5dO1xuXG5leHBvcnQgY2xhc3MgR2FtZVVJIHtcbiAgcHJpdmF0ZSBtYWluTWVudSA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdtYWluLW1lbnUnKSE7XG4gIHByaXZhdGUgaHVkID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2h1ZCcpITtcbiAgcHJpdmF0ZSBzY3JlZW5BdXJhID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ3NjcmVlbi1hdXJhJykhO1xuICBwcml2YXRlIHBhdXNlTW9kYWwgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgncGF1c2UtbW9kYWwnKSE7XG4gIHByaXZhdGUgc2V0dGluZ3NNb2RhbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdzZXR0aW5ncy1tb2RhbCcpITtcbiAgcHJpdmF0ZSBjcmVkaXRzTW9kYWwgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnY3JlZGl0cy1tb2RhbCcpITtcbiAgcHJpdmF0ZSB2aWN0b3J5TW9kYWwgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgndmljdG9yeS1tb2RhbCcpITtcblxuICBwcml2YXRlIGJ0bkNvbnRpbnVlID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1jb250aW51ZScpITtcbiAgcHJpdmF0ZSBidG5IdWRNdXRlID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1odWQtbXV0ZScpITtcbiAgcHJpdmF0ZSBodWRTdGFnZVRhZyA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdodWQtc3RhZ2UtdGFnJykhO1xuICBwcml2YXRlIGh1ZE9iamVjdGl2ZSA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdodWQtb2JqZWN0aXZlJykhO1xuICBwcml2YXRlIGNvbXBhc3NUcmFjayA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdjb21wYXNzLXRyYWNrJykhO1xuICBwcml2YXRlIHJldGljbGUgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgncmV0aWNsZScpITtcbiAgcHJpdmF0ZSBjb250ZXh0UHJvbXB0ID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2NvbnRleHQtcHJvbXB0JykhO1xuICBwcml2YXRlIHByb21wdEtleSA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdwcm9tcHQta2V5JykhO1xuICBwcml2YXRlIHByb21wdFRleHQgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgncHJvbXB0LXRleHQnKSE7XG4gIHByaXZhdGUgdG9hc3RFbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCd0b2FzdC1tc2cnKSE7XG4gIHByaXZhdGUgdmVzc2VsSWNvbiA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCd2ZXNzZWwtaWNvbicpITtcbiAgcHJpdmF0ZSB2ZXNzZWxTdGF0ZVRhZyA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCd2ZXNzZWwtc3RhdGUtdGFnJykhO1xuICBwcml2YXRlIHZlc3NlbE5hbWUgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgndmVzc2VsLW5hbWUnKSE7XG4gIHByaXZhdGUgYWJpbGl0eU5hbWUgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnYWJpbGl0eS1uYW1lJykhO1xuICBwcml2YXRlIGFiaWxpdHlTdWIgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnYWJpbGl0eS1zdWInKSE7XG4gIHByaXZhdGUgYWJpbGl0eUNkRmlsbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdhYmlsaXR5LWNkLWZpbGwnKSE7XG4gIHByaXZhdGUgaGludEV4aXQgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnaGludC1leGl0JykhO1xuICBwcml2YXRlIHN0YXRUaW1lID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ3N0YXQtdGltZScpITtcbiAgcHJpdmF0ZSBzdGF0UG9zc2Vzc2lvbnMgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnc3RhdC1wb3NzZXNzaW9ucycpITtcblxuICAvLyBTZXR0aW5ncyBpbnB1dHNcbiAgcHJpdmF0ZSBzZXRNYXN0ZXIgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnc2V0LW1hc3RlcicpIGFzIEhUTUxJbnB1dEVsZW1lbnQ7XG4gIHByaXZhdGUgc2V0TXVzaWMgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnc2V0LW11c2ljJykgYXMgSFRNTElucHV0RWxlbWVudDtcbiAgcHJpdmF0ZSBzZXRTZnggPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnc2V0LXNmeCcpIGFzIEhUTUxJbnB1dEVsZW1lbnQ7XG4gIHByaXZhdGUgc2V0U2VucyA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdzZXQtc2VucycpIGFzIEhUTUxJbnB1dEVsZW1lbnQ7XG4gIHByaXZhdGUgc2V0SW52ZXJ0ID0gZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ3NldC1pbnZlcnQnKSBhcyBIVE1MSW5wdXRFbGVtZW50O1xuXG4gIHByaXZhdGUgY29tcGFzc1RpY2tzOiBBcnJheTx7IGVsOiBIVE1MU3BhbkVsZW1lbnQ7IGFuZ2xlOiBudW1iZXIgfT4gPSBbXTtcbiAgcHJpdmF0ZSBjb21wYXNzTWFya2VyOiBIVE1MRGl2RWxlbWVudDtcbiAgcHJpdmF0ZSB0b2FzdFRpbWVyID0gMDtcbiAgcHJpdmF0ZSBzZXR0aW5nczogR2FtZVNldHRpbmdzO1xuICBwcml2YXRlIHNldHRpbmdzUmV0dXJuVG9QYXVzZSA9IGZhbHNlO1xuXG4gIGNvbnN0cnVjdG9yKHNldHRpbmdzOiBHYW1lU2V0dGluZ3MsIGhhbmRsZXJzOiBVSUhhbmRsZXJzKSB7XG4gICAgdGhpcy5zZXR0aW5ncyA9IHsgLi4uc2V0dGluZ3MgfTtcblxuICAgIC8vIEJ1aWxkIGNvbXBhc3MgdGlja3Mgb25jZVxuICAgIGZvciAoY29uc3QgcHQgb2YgQ09NUEFTU19QT0lOVFMpIHtcbiAgICAgIGNvbnN0IGVsID0gZG9jdW1lbnQuY3JlYXRlRWxlbWVudCgnc3BhbicpO1xuICAgICAgZWwuY2xhc3NOYW1lID0gcHQuY2FyZGluYWwgPyAnY29tcGFzcy10aWNrIGNhcmRpbmFsJyA6ICdjb21wYXNzLXRpY2snO1xuICAgICAgZWwudGV4dENvbnRlbnQgPSBwdC5sYWJlbDtcbiAgICAgIHRoaXMuY29tcGFzc1RyYWNrLmFwcGVuZENoaWxkKGVsKTtcbiAgICAgIHRoaXMuY29tcGFzc1RpY2tzLnB1c2goeyBlbCwgYW5nbGU6IHB0LmFuZ2xlIH0pO1xuICAgIH1cbiAgICB0aGlzLmNvbXBhc3NNYXJrZXIgPSBkb2N1bWVudC5jcmVhdGVFbGVtZW50KCdkaXYnKTtcbiAgICB0aGlzLmNvbXBhc3NNYXJrZXIuY2xhc3NOYW1lID0gJ2NvbXBhc3MtbWFya2VyJztcbiAgICB0aGlzLmNvbXBhc3NUcmFjay5hcHBlbmRDaGlsZCh0aGlzLmNvbXBhc3NNYXJrZXIpO1xuXG4gICAgLy8gQ29hcnNlLXBvaW50ZXIgY29weSB1cGRhdGVcbiAgICBpZiAod2luZG93Lm1hdGNoTWVkaWEgJiYgd2luZG93Lm1hdGNoTWVkaWEoJyhwb2ludGVyOiBjb2Fyc2UpJykubWF0Y2hlcykge1xuICAgICAgY29uc3QgaGludCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdtZW51LWNvbnRyb2xzLWhpbnQnKTtcbiAgICAgIGlmIChoaW50KSB7XG4gICAgICAgIGhpbnQudGV4dENvbnRlbnQgPSAnTGVmdCBQYWQgTW92ZSBcdTIwMjIgRHJhZyB0byBMb29rIFx1MjAyMiBUb3VjaCBCdXR0b25zIHRvIFBvc3Nlc3MsIEV4aXQgJiBVc2UgQWJpbGl0aWVzJztcbiAgICAgIH1cbiAgICB9XG5cbiAgICAvLyBCaW5kIE1lbnUgJiBNb2RhbCBidXR0b25zXG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1uZXctZ2FtZScpPy5hZGRFdmVudExpc3RlbmVyKCdjbGljaycsICgpID0+IGhhbmRsZXJzLm9uTmV3R2FtZSgpKTtcbiAgICB0aGlzLmJ0bkNvbnRpbnVlLmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4gaGFuZGxlcnMub25Db250aW51ZSgpKTtcbiAgICBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnYnRuLXNldHRpbmdzJyk/LmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4ge1xuICAgICAgdGhpcy5zZXR0aW5nc1JldHVyblRvUGF1c2UgPSBmYWxzZTtcbiAgICAgIHRoaXMuc2V0dGluZ3NNb2RhbC5jbGFzc0xpc3QuYWRkKCdvcGVuJyk7XG4gICAgfSk7XG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1jcmVkaXRzJyk/LmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4ge1xuICAgICAgdGhpcy5jcmVkaXRzTW9kYWwuY2xhc3NMaXN0LmFkZCgnb3BlbicpO1xuICAgIH0pO1xuICAgIGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdidG4tY3JlZGl0cy1jbG9zZScpPy5hZGRFdmVudExpc3RlbmVyKCdjbGljaycsICgpID0+IHtcbiAgICAgIHRoaXMuY3JlZGl0c01vZGFsLmNsYXNzTGlzdC5yZW1vdmUoJ29wZW4nKTtcbiAgICB9KTtcblxuICAgIC8vIFBhdXNlIGJ1dHRvbnNcbiAgICBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnYnRuLXJlc3VtZScpPy5hZGRFdmVudExpc3RlbmVyKCdjbGljaycsICgpID0+IGhhbmRsZXJzLm9uUmVzdW1lKCkpO1xuICAgIGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdidG4tcmVzdGFydCcpPy5hZGRFdmVudExpc3RlbmVyKCdjbGljaycsICgpID0+IGhhbmRsZXJzLm9uUmVzdGFydCgpKTtcbiAgICBkb2N1bWVudC5nZXRFbGVtZW50QnlJZCgnYnRuLXBhdXNlLXNldHRpbmdzJyk/LmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4ge1xuICAgICAgdGhpcy5zZXR0aW5nc1JldHVyblRvUGF1c2UgPSB0cnVlO1xuICAgICAgdGhpcy5wYXVzZU1vZGFsLmNsYXNzTGlzdC5yZW1vdmUoJ29wZW4nKTtcbiAgICAgIHRoaXMuc2V0dGluZ3NNb2RhbC5jbGFzc0xpc3QuYWRkKCdvcGVuJyk7XG4gICAgfSk7XG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1tYWluLW1lbnUnKT8uYWRkRXZlbnRMaXN0ZW5lcignY2xpY2snLCAoKSA9PiBoYW5kbGVycy5vbk1haW5NZW51KCkpO1xuXG4gICAgLy8gSFVEIHRvcC1yaWdodCBidXR0b25zXG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1odWQtcGF1c2UnKT8uYWRkRXZlbnRMaXN0ZW5lcignY2xpY2snLCAoKSA9PiBoYW5kbGVycy5vblBhdXNlQ2xpY2soKSk7XG4gICAgdGhpcy5idG5IdWRNdXRlLmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4gaGFuZGxlcnMub25NdXRlVG9nZ2xlKCkpO1xuXG4gICAgLy8gVmljdG9yeSBidXR0b25zXG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1wbGF5LWFnYWluJyk/LmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4gaGFuZGxlcnMub25SZXN0YXJ0KCkpO1xuICAgIGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdidG4tdmljdG9yeS1tZW51Jyk/LmFkZEV2ZW50TGlzdGVuZXIoJ2NsaWNrJywgKCkgPT4gaGFuZGxlcnMub25NYWluTWVudSgpKTtcblxuICAgIC8vIFNldHRpbmdzIGNvbnRyb2xzXG4gICAgdGhpcy5zeW5jU2V0dGluZ3NJbnB1dHMoc2V0dGluZ3MpO1xuICAgIGNvbnN0IGVtaXRTZXR0aW5ncyA9ICgpID0+IHtcbiAgICAgIHRoaXMuc2V0dGluZ3MgPSB7XG4gICAgICAgIC4uLnRoaXMuc2V0dGluZ3MsXG4gICAgICAgIG1hc3RlclZvbHVtZTogcGFyc2VGbG9hdCh0aGlzLnNldE1hc3Rlci52YWx1ZSksXG4gICAgICAgIG11c2ljVm9sdW1lOiBwYXJzZUZsb2F0KHRoaXMuc2V0TXVzaWMudmFsdWUpLFxuICAgICAgICBzZnhWb2x1bWU6IHBhcnNlRmxvYXQodGhpcy5zZXRTZngudmFsdWUpLFxuICAgICAgICBzZW5zaXRpdml0eTogcGFyc2VGbG9hdCh0aGlzLnNldFNlbnMudmFsdWUpLFxuICAgICAgICBpbnZlcnRZOiB0aGlzLnNldEludmVydC5jaGVja2VkLFxuICAgICAgfTtcbiAgICAgIGhhbmRsZXJzLm9uU2V0dGluZ3NDaGFuZ2UoeyAuLi50aGlzLnNldHRpbmdzIH0pO1xuICAgIH07XG4gICAgdGhpcy5zZXRNYXN0ZXIuYWRkRXZlbnRMaXN0ZW5lcignaW5wdXQnLCBlbWl0U2V0dGluZ3MpO1xuICAgIHRoaXMuc2V0TXVzaWMuYWRkRXZlbnRMaXN0ZW5lcignaW5wdXQnLCBlbWl0U2V0dGluZ3MpO1xuICAgIHRoaXMuc2V0U2Z4LmFkZEV2ZW50TGlzdGVuZXIoJ2lucHV0JywgZW1pdFNldHRpbmdzKTtcbiAgICB0aGlzLnNldFNlbnMuYWRkRXZlbnRMaXN0ZW5lcignaW5wdXQnLCBlbWl0U2V0dGluZ3MpO1xuICAgIHRoaXMuc2V0SW52ZXJ0LmFkZEV2ZW50TGlzdGVuZXIoJ2NoYW5nZScsIGVtaXRTZXR0aW5ncyk7XG4gICAgZG9jdW1lbnQuZ2V0RWxlbWVudEJ5SWQoJ2J0bi1zZXR0aW5ncy1jbG9zZScpPy5hZGRFdmVudExpc3RlbmVyKCdjbGljaycsICgpID0+IHtcbiAgICAgIHRoaXMuc2V0dGluZ3NNb2RhbC5jbGFzc0xpc3QucmVtb3ZlKCdvcGVuJyk7XG4gICAgICBpZiAodGhpcy5zZXR0aW5nc1JldHVyblRvUGF1c2UpIHtcbiAgICAgICAgdGhpcy5wYXVzZU1vZGFsLmNsYXNzTGlzdC5hZGQoJ29wZW4nKTtcbiAgICAgIH1cbiAgICB9KTtcbiAgfVxuXG4gIHB1YmxpYyBzeW5jU2V0dGluZ3NJbnB1dHMoc2V0dGluZ3M6IEdhbWVTZXR0aW5ncyk6IHZvaWQge1xuICAgIHRoaXMuc2V0dGluZ3MgPSB7IC4uLnNldHRpbmdzIH07XG4gICAgdGhpcy5zZXRNYXN0ZXIudmFsdWUgPSBTdHJpbmcoc2V0dGluZ3MubWFzdGVyVm9sdW1lKTtcbiAgICB0aGlzLnNldE11c2ljLnZhbHVlID0gU3RyaW5nKHNldHRpbmdzLm11c2ljVm9sdW1lKTtcbiAgICB0aGlzLnNldFNmeC52YWx1ZSA9IFN0cmluZyhzZXR0aW5ncy5zZnhWb2x1bWUpO1xuICAgIHRoaXMuc2V0U2Vucy52YWx1ZSA9IFN0cmluZyhzZXR0aW5ncy5zZW5zaXRpdml0eSk7XG4gICAgdGhpcy5zZXRJbnZlcnQuY2hlY2tlZCA9IHNldHRpbmdzLmludmVydFk7XG4gICAgdGhpcy5idG5IdWRNdXRlLnRleHRDb250ZW50ID0gc2V0dGluZ3MubXV0ZWQgPyAnTVVURScgOiAnU0ZYJztcbiAgfVxuXG4gIHB1YmxpYyBzZXRIYXNTYXZlKGhhc1NhdmU6IGJvb2xlYW4pOiB2b2lkIHtcbiAgICB0aGlzLmJ0bkNvbnRpbnVlLmNsYXNzTGlzdC50b2dnbGUoJ2hpZGRlbicsICFoYXNTYXZlKTtcbiAgfVxuXG4gIHB1YmxpYyBzZXRTY3JlZW4oc2NyZWVuOiBHYW1lU2NyZWVuKTogdm9pZCB7XG4gICAgdGhpcy5tYWluTWVudS5jbGFzc0xpc3QudG9nZ2xlKCdoaWRkZW4nLCBzY3JlZW4gIT09ICd0aXRsZScpO1xuICAgIHRoaXMuaHVkLmNsYXNzTGlzdC50b2dnbGUoJ3Zpc2libGUnLCBzY3JlZW4gPT09ICdwbGF5aW5nJyk7XG4gICAgdGhpcy5wYXVzZU1vZGFsLmNsYXNzTGlzdC50b2dnbGUoJ29wZW4nLCBzY3JlZW4gPT09ICdwYXVzZWQnKTtcbiAgICB0aGlzLnZpY3RvcnlNb2RhbC5jbGFzc0xpc3QudG9nZ2xlKCdvcGVuJywgc2NyZWVuID09PSAnZ2FtZW92ZXInKTtcbiAgICBpZiAoc2NyZWVuICE9PSAncGF1c2VkJykge1xuICAgICAgdGhpcy5zZXR0aW5nc01vZGFsLmNsYXNzTGlzdC5yZW1vdmUoJ29wZW4nKTtcbiAgICB9XG4gICAgaWYgKHNjcmVlbiAhPT0gJ3RpdGxlJykge1xuICAgICAgdGhpcy5jcmVkaXRzTW9kYWwuY2xhc3NMaXN0LnJlbW92ZSgnb3BlbicpO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyB1cGRhdGVCb2R5KGJvZHk6IEJvZHlTcGVjaWVzKTogdm9pZCB7XG4gICAgY29uc3QgY2ZnID0gQk9EWV9DT05GSUdTW2JvZHldO1xuICAgIHRoaXMudmVzc2VsSWNvbi5pbm5lckhUTUwgPSBjZmcuaWNvblN2ZztcbiAgICB0aGlzLnZlc3NlbFN0YXRlVGFnLnRleHRDb250ZW50ID0gY2ZnLnNwZWNpZXNUYWc7XG4gICAgdGhpcy52ZXNzZWxOYW1lLnRleHRDb250ZW50ID0gY2ZnLm5hbWU7XG4gICAgdGhpcy5hYmlsaXR5TmFtZS50ZXh0Q29udGVudCA9IGNmZy5hYmlsaXR5TmFtZTtcbiAgICB0aGlzLmFiaWxpdHlTdWIudGV4dENvbnRlbnQgPSBjZmcuYWJpbGl0eURlc2M7XG4gICAgdGhpcy5oaW50RXhpdC5zdHlsZS5kaXNwbGF5ID0gYm9keSA9PT0gJ2VjaG8nID8gJ25vbmUnIDogJ2lubGluZSc7XG4gIH1cblxuICBwdWJsaWMgdXBkYXRlQXVyYShib2R5OiBCb2R5U3BlY2llcywgc2NlbnRBY3RpdmU6IGJvb2xlYW4pOiB2b2lkIHtcbiAgICB0aGlzLnNjcmVlbkF1cmEuY2xhc3NMaXN0LnRvZ2dsZSgnc2NlbnQtbW9kZScsIHNjZW50QWN0aXZlKTtcbiAgICB0aGlzLnNjcmVlbkF1cmEuY2xhc3NMaXN0LnRvZ2dsZSgnZWNoby1tb2RlJywgIXNjZW50QWN0aXZlICYmIGJvZHkgPT09ICdlY2hvJyk7XG4gIH1cblxuICBwdWJsaWMgdXBkYXRlU3RhZ2Uoc3RhZ2U6IE1pc3Npb25TdGFnZSk6IHZvaWQge1xuICAgIGNvbnN0IGluZm8gPSBTVEFHRV9JTkZPW3N0YWdlXTtcbiAgICB0aGlzLmh1ZFN0YWdlVGFnLnRleHRDb250ZW50ID0gaW5mby50YWc7XG4gICAgdGhpcy5odWRPYmplY3RpdmUudGV4dENvbnRlbnQgPSBpbmZvLnRleHQ7XG4gIH1cblxuICBwdWJsaWMgdXBkYXRlQWJpbGl0eUNvb2xkb3duKHJlYWR5RnJhY3Rpb246IG51bWJlcik6IHZvaWQge1xuICAgIHRoaXMuYWJpbGl0eUNkRmlsbC5zdHlsZS53aWR0aCA9IGAke01hdGgubWF4KDAsIE1hdGgubWluKDEwMCwgcmVhZHlGcmFjdGlvbiAqIDEwMCkpfSVgO1xuICB9XG5cbiAgcHVibGljIHNldENvbnRleHRQcm9tcHQoa2V5OiBzdHJpbmcgfCBudWxsLCB0ZXh0OiBzdHJpbmcgfCBudWxsKTogdm9pZCB7XG4gICAgaWYgKGtleSAmJiB0ZXh0KSB7XG4gICAgICB0aGlzLnByb21wdEtleS50ZXh0Q29udGVudCA9IGtleTtcbiAgICAgIHRoaXMucHJvbXB0VGV4dC50ZXh0Q29udGVudCA9IHRleHQ7XG4gICAgICB0aGlzLmNvbnRleHRQcm9tcHQuY2xhc3NMaXN0LmFkZCgndmlzaWJsZScpO1xuICAgICAgdGhpcy5yZXRpY2xlLmNsYXNzTGlzdC5hZGQoJ2xvY2tlZCcpO1xuICAgIH0gZWxzZSB7XG4gICAgICB0aGlzLmNvbnRleHRQcm9tcHQuY2xhc3NMaXN0LnJlbW92ZSgndmlzaWJsZScpO1xuICAgICAgdGhpcy5yZXRpY2xlLmNsYXNzTGlzdC5yZW1vdmUoJ2xvY2tlZCcpO1xuICAgIH1cbiAgfVxuXG4gIHB1YmxpYyBzaG93VG9hc3QobWVzc2FnZTogc3RyaW5nLCBkdXJhdGlvbiA9IDMuMCk6IHZvaWQge1xuICAgIHRoaXMudG9hc3RFbC50ZXh0Q29udGVudCA9IG1lc3NhZ2U7XG4gICAgdGhpcy50b2FzdEVsLmNsYXNzTGlzdC5hZGQoJ3Zpc2libGUnKTtcbiAgICB0aGlzLnRvYXN0VGltZXIgPSBkdXJhdGlvbjtcbiAgfVxuXG4gIHB1YmxpYyB1cGRhdGVUb2FzdChkdDogbnVtYmVyKTogdm9pZCB7XG4gICAgaWYgKHRoaXMudG9hc3RUaW1lciA+IDApIHtcbiAgICAgIHRoaXMudG9hc3RUaW1lciAtPSBkdDtcbiAgICAgIGlmICh0aGlzLnRvYXN0VGltZXIgPD0gMCkge1xuICAgICAgICB0aGlzLnRvYXN0RWwuY2xhc3NMaXN0LnJlbW92ZSgndmlzaWJsZScpO1xuICAgICAgfVxuICAgIH1cbiAgfVxuXG4gIC8qKlxuICAgKiBVcGRhdGVzIHRoZSBtaW5pbWFsaXN0IHRvcCBjb21wYXNzIGJhciB1c2luZyBjYW1lcmEgeWF3ICgwID0gTm9ydGgvLVopIGFuZCBhbmdsZSB0byBjdXJyZW50IG9iamVjdGl2ZS5cbiAgICovXG4gIHB1YmxpYyB1cGRhdGVDb21wYXNzKGNhbWVyYVlhdzogbnVtYmVyLCBvYmplY3RpdmVXb3JsZEFuZ2xlOiBudW1iZXIpOiB2b2lkIHtcbiAgICAvLyBDYW1lcmEgaGVhZGluZyBpbiBjb21wYXNzIHNwYWNlICgwID0gTm9ydGgsICtQSS8yID0gRWFzdCwgLVBJLzIgPSBXZXN0KVxuICAgIGNvbnN0IGhlYWRpbmcgPSAtY2FtZXJhWWF3O1xuICAgIGNvbnN0IGZvdlNwYW4gPSBNYXRoLlBJICogMC43MjtcblxuICAgIGNvbnN0IHdyYXAgPSAoYTogbnVtYmVyKSA9PiB7XG4gICAgICBsZXQgciA9IGE7XG4gICAgICB3aGlsZSAociA+IE1hdGguUEkpIHIgLT0gTWF0aC5QSSAqIDI7XG4gICAgICB3aGlsZSAociA8IC1NYXRoLlBJKSByICs9IE1hdGguUEkgKiAyO1xuICAgICAgcmV0dXJuIHI7XG4gICAgfTtcblxuICAgIGZvciAoY29uc3QgdCBvZiB0aGlzLmNvbXBhc3NUaWNrcykge1xuICAgICAgY29uc3QgZGlmZiA9IHdyYXAodC5hbmdsZSAtIGhlYWRpbmcpO1xuICAgICAgaWYgKE1hdGguYWJzKGRpZmYpID4gZm92U3BhbiAqIDAuNTUpIHtcbiAgICAgICAgdC5lbC5zdHlsZS5kaXNwbGF5ID0gJ25vbmUnO1xuICAgICAgfSBlbHNlIHtcbiAgICAgICAgdC5lbC5zdHlsZS5kaXNwbGF5ID0gJ2Jsb2NrJztcbiAgICAgICAgY29uc3QgcGN0ID0gNTAgKyAoZGlmZiAvIGZvdlNwYW4pICogMTAwO1xuICAgICAgICB0LmVsLnN0eWxlLmxlZnQgPSBgJHtwY3R9JWA7XG4gICAgICB9XG4gICAgfVxuXG4gICAgY29uc3Qgb2JqRGlmZiA9IHdyYXAob2JqZWN0aXZlV29ybGRBbmdsZSAtIGhlYWRpbmcpO1xuICAgIGNvbnN0IGNsYW1wZWRQY3QgPSBNYXRoLm1heCg2LCBNYXRoLm1pbig5NCwgNTAgKyAob2JqRGlmZiAvIGZvdlNwYW4pICogMTAwKSk7XG4gICAgdGhpcy5jb21wYXNzTWFya2VyLnN0eWxlLmxlZnQgPSBgJHtjbGFtcGVkUGN0fSVgO1xuICB9XG5cbiAgcHVibGljIHNob3dWaWN0b3J5KGVsYXBzZWRTZWNvbmRzOiBudW1iZXIsIHBvc3Nlc3Npb25zOiBudW1iZXIpOiB2b2lkIHtcbiAgICBjb25zdCBtaW5zID0gTWF0aC5mbG9vcihlbGFwc2VkU2Vjb25kcyAvIDYwKTtcbiAgICBjb25zdCBzZWNzID0gTWF0aC5mbG9vcihlbGFwc2VkU2Vjb25kcyAlIDYwKTtcbiAgICB0aGlzLnN0YXRUaW1lLnRleHRDb250ZW50ID0gYCR7U3RyaW5nKG1pbnMpLnBhZFN0YXJ0KDIsICcwJyl9OiR7U3RyaW5nKHNlY3MpLnBhZFN0YXJ0KDIsICcwJyl9YDtcbiAgICB0aGlzLnN0YXRQb3NzZXNzaW9ucy50ZXh0Q29udGVudCA9IFN0cmluZyhNYXRoLm1heCgzLCBwb3NzZXNzaW9ucykpO1xuICAgIHRoaXMuc2V0U2NyZWVuKCdnYW1lb3ZlcicpO1xuICB9XG59XG4iLCAiaW1wb3J0ICogYXMgVEhSRUUgZnJvbSAndGhyZWUnO1xuaW1wb3J0IHsgR0xURkxvYWRlciB9IGZyb20gJ3RocmVlL2FkZG9ucy9sb2FkZXJzL0dMVEZMb2FkZXIuanMnO1xuXG5leHBvcnQgaW50ZXJmYWNlIEJveENvbGxpZGVyIHtcbiAgaWQ6IHN0cmluZztcbiAgbWluWDogbnVtYmVyO1xuICBtYXhYOiBudW1iZXI7XG4gIG1pblk6IG51bWJlcjtcbiAgbWF4WTogbnVtYmVyO1xuICBtaW5aOiBudW1iZXI7XG4gIG1heFo6IG51bWJlcjtcbiAgYWN0aXZlOiBib29sZWFuO1xuICAvKiogSWYgdHJ1ZSwgZW50aXRpZXMgc2hvcnRlciB0aGFuIGNlaWxpbmdIZWlnaHQgKGxpa2UgdGhlIEZveCkgY2FuIHBhc3MgdW5kZXIhICovXG4gIGNlaWxpbmdIZWlnaHQ/OiBudW1iZXI7XG4gIC8qKiBJZiB0cnVlLCBibG9ja3MgRWNobyBzcGlyaXR1YWwgZm9ybSBhcyB3ZWxsIGFzIHRhbGwgYm9kaWVzICovXG4gIGJsb2Nrc0VjaG8/OiBib29sZWFuO1xufVxuXG5leHBvcnQgaW50ZXJmYWNlIEN5bGluZGVyQ29sbGlkZXIge1xuICB4OiBudW1iZXI7XG4gIHo6IG51bWJlcjtcbiAgcmFkaXVzOiBudW1iZXI7XG59XG5cbmludGVyZmFjZSBEZWJyaXNDaHVuayB7XG4gIG1lc2g6IFRIUkVFLk1lc2g7XG4gIHZlbDogVEhSRUUuVmVjdG9yMztcbiAgcm90VmVsOiBUSFJFRS5WZWN0b3IzO1xuICBzZXR0bGVkOiBib29sZWFuO1xufVxuXG5leHBvcnQgY2xhc3MgRm9yZ290dGVuVmFsbGV5V29ybGQge1xuICBwdWJsaWMgcmVhZG9ubHkgZ3JvdXAgPSBuZXcgVEhSRUUuR3JvdXAoKTtcbiAgcHVibGljIHJlYWRvbmx5IGNhbWVyYVJheU1lc2hlczogVEhSRUUuT2JqZWN0M0RbXSA9IFtdO1xuICBwdWJsaWMgcmVhZG9ubHkgYm94Q29sbGlkZXJzOiBCb3hDb2xsaWRlcltdID0gW107XG4gIHB1YmxpYyByZWFkb25seSBjeWxDb2xsaWRlcnM6IEN5bGluZGVyQ29sbGlkZXJbXSA9IFtdO1xuXG4gIC8vIEtleSBpbnRlcmFjdGl2ZSB3b3JsZCBsYW5kbWFya3NcbiAgcHVibGljIHJlYWRvbmx5IGZveFR1bm5lbEVudHJhbmNlID0gbmV3IFRIUkVFLlZlY3RvcjMoMTQsIDAsIDEwKTtcbiAgcHVibGljIHJlYWRvbmx5IGZveFR1bm5lbEV4aXQgPSBuZXcgVEhSRUUuVmVjdG9yMygxNCwgMCwgLTIpO1xuICBwdWJsaWMgcmVhZG9ubHkgcnVuZVBlZGVzdGFsUG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoOS4yLCAwLCAtMTQuMik7XG4gIHB1YmxpYyByZWFkb25seSBzZWFsZWRHYXRlUG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoMCwgMCwgLTIyKTtcbiAgcHVibGljIHJlYWRvbmx5IGNyYWNrZWRXYWxsUG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoLTE0LCAwLCAtNDgpO1xuICBwdWJsaWMgcmVhZG9ubHkgc2FuY3R1YXJ5UG9zID0gbmV3IFRIUkVFLlZlY3RvcjMoLTE2LCAwLCAtNjYpO1xuXG4gIC8vIEludGVyYWN0aXZlIHZpc3VhbCByZWZlcmVuY2VzXG4gIHByaXZhdGUgZ2F0ZU1lc2ghOiBUSFJFRS5NZXNoO1xuICBwcml2YXRlIGdhdGVPcGVuUHJvZ3Jlc3MgPSAwO1xuICBwdWJsaWMgZ2F0ZU9wZW4gPSBmYWxzZTtcbiAgcHJpdmF0ZSBnYXRlQ29sbGlkZXIhOiBCb3hDb2xsaWRlcjtcblxuICBwcml2YXRlIHJ1bmVDcnlzdGFsITogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSBydW5lTGlnaHQhOiBUSFJFRS5Qb2ludExpZ2h0O1xuXG4gIHByaXZhdGUgY3JhY2tlZFdhbGxHcm91cCA9IG5ldyBUSFJFRS5Hcm91cCgpO1xuICBwcml2YXRlIGNyYWNrZWRXYWxsQ29sbGlkZXIhOiBCb3hDb2xsaWRlcjtcbiAgcHVibGljIHdhbGxTaGF0dGVyZWQgPSBmYWxzZTtcbiAgcHJpdmF0ZSBkZWJyaXNDaHVua3M6IERlYnJpc0NodW5rW10gPSBbXTtcblxuICAvLyBPcHRpb25hbCB0YWN0aWxlIFN0b25lYmFjayBib3VsZGVyICYgcHJlc3N1cmUgcGxhdGVcbiAgcHVibGljIGJvdWxkZXJNZXNoITogVEhSRUUuTWVzaDtcbiAgcHVibGljIGJvdWxkZXJQb3MgPSBuZXcgVEhSRUUuVmVjdG9yMygtNi41LCAwLCAtNDQpO1xuICBwdWJsaWMgcHJlc3N1cmVQbGF0ZVBvcyA9IG5ldyBUSFJFRS5WZWN0b3IzKC0xMC4wLCAwLCAtNDQpO1xuICBwdWJsaWMgcGxhdGVBY3RpdmF0ZWQgPSBmYWxzZTtcbiAgcHJpdmF0ZSBwbGF0ZU1lc2ghOiBUSFJFRS5NZXNoO1xuXG4gIC8vIFNjZW50IHZpc2lvbiBoaWRkZW4gdHJhaWwgKGlsbHVtaW5hdGVzIHdoZW4gRm94IGFjdGl2YXRlcyBGKVxuICBwcml2YXRlIHNjZW50R3JvdXAgPSBuZXcgVEhSRUUuR3JvdXAoKTtcbiAgcHJpdmF0ZSBzY2VudE5vZGVzOiBUSFJFRS5NZXNoW10gPSBbXTtcbiAgcHVibGljIHNjZW50SW50ZW5zaXR5ID0gMDtcblxuICAvLyBTYW5jdHVhcnkgYXdha2VuaW5nIGVsZW1lbnRzXG4gIHByaXZhdGUgc2FuY3R1YXJ5Q3J5c3RhbDogVEhSRUUuT2JqZWN0M0QgfCBudWxsID0gbnVsbDtcbiAgcHJpdmF0ZSBhd2FrZW5pbmdCZWFtczogVEhSRUUuTWVzaFtdID0gW107XG4gIHByaXZhdGUgYXdha2VuaW5nTGlnaHQhOiBUSFJFRS5Qb2ludExpZ2h0O1xuICBwdWJsaWMgYXdha2VuaW5nUHJvZ3Jlc3MgPSAwO1xuXG4gIC8vIEFuaW1hdGVkIHdhdGVyLCB3YXRlcmZhbGwsIGFuZCBmbG9hdGluZyBmb3Jlc3QgbW90ZXNcbiAgcHJpdmF0ZSB3YXRlck1lc2ghOiBUSFJFRS5NZXNoO1xuICBwcml2YXRlIHdhdGVyZmFsbFBhcnRpY2xlcyE6IFRIUkVFLlBvaW50cztcbiAgcHJpdmF0ZSBmb3Jlc3RNb3RlcyE6IFRIUkVFLlBvaW50cztcbiAgcHJpdmF0ZSBzaG9ja3dhdmVSaW5nITogVEhSRUUuTWVzaDtcbiAgcHJpdmF0ZSBzaG9ja3dhdmVUaW1lciA9IDA7XG4gIHByaXZhdGUgdGltZSA9IDA7XG5cbiAgLy8gVGV4dHVyZXNcbiAgcHJpdmF0ZSBncmFzc1RleDogVEhSRUUuVGV4dHVyZTtcbiAgcHJpdmF0ZSBzdG9uZVRleDogVEhSRUUuVGV4dHVyZTtcblxuICBjb25zdHJ1Y3RvcihzY2VuZTogVEhSRUUuU2NlbmUpIHtcbiAgICBjb25zdCB0ZXhMb2FkZXIgPSBuZXcgVEhSRUUuVGV4dHVyZUxvYWRlcigpO1xuICAgIHRoaXMuZ3Jhc3NUZXggPSB0ZXhMb2FkZXIubG9hZCgnYXNzZXRzL3RleHR1cmVzL2dyYXNzX21vc3MucG5nJyk7XG4gICAgdGhpcy5ncmFzc1RleC5jb2xvclNwYWNlID0gVEhSRUUuU1JHQkNvbG9yU3BhY2U7XG4gICAgdGhpcy5ncmFzc1RleC53cmFwUyA9IFRIUkVFLlJlcGVhdFdyYXBwaW5nO1xuICAgIHRoaXMuZ3Jhc3NUZXgud3JhcFQgPSBUSFJFRS5SZXBlYXRXcmFwcGluZztcbiAgICB0aGlzLmdyYXNzVGV4LnJlcGVhdC5zZXQoMjQsIDI0KTtcblxuICAgIHRoaXMuc3RvbmVUZXggPSB0ZXhMb2FkZXIubG9hZCgnYXNzZXRzL3RleHR1cmVzL2FuY2llbnRfc3RvbmUucG5nJyk7XG4gICAgdGhpcy5zdG9uZVRleC5jb2xvclNwYWNlID0gVEhSRUUuU1JHQkNvbG9yU3BhY2U7XG4gICAgdGhpcy5zdG9uZVRleC53cmFwUyA9IFRIUkVFLlJlcGVhdFdyYXBwaW5nO1xuICAgIHRoaXMuc3RvbmVUZXgud3JhcFQgPSBUSFJFRS5SZXBlYXRXcmFwcGluZztcbiAgICB0aGlzLnN0b25lVGV4LnJlcGVhdC5zZXQoMywgMik7XG5cbiAgICB0aGlzLmJ1aWxkVGVycmFpbigpO1xuICAgIHRoaXMuYnVpbGRSaXZlckFuZFdhdGVyZmFsbCgpO1xuICAgIHRoaXMuYnVpbGRTdGFnZTFGb3hUdW5uZWwoKTtcbiAgICB0aGlzLmJ1aWxkU3RhZ2UyUnVpbkdhdGUoKTtcbiAgICB0aGlzLmJ1aWxkU3RhZ2UzQ3JhY2tlZFdhbGxBbmRCb3VsZGVyKCk7XG4gICAgdGhpcy5idWlsZFNjZW50VHJhaWwoKTtcbiAgICB0aGlzLmJ1aWxkQXRtb3NwaGVyaWNNb3RlcygpO1xuICAgIHRoaXMuYnVpbGRTaG9ja3dhdmVSaW5nKCk7XG5cbiAgICBzY2VuZS5hZGQodGhpcy5ncm91cCk7XG4gIH1cblxuICAvKipcbiAgICogQ29udGludW91cyBhbmFseXRpY2FsIGhlaWdodGZpZWxkIGZvciBUaGUgRm9yZ290dGVuIFZhbGxleS5cbiAgICogRmxhdCBwbGF5YWJsZSBjbGVhcmluZ3MgJiBwYXRod2F5cywgZ2VudGxlIHJvbGxpbmcgaGlsbHMsIGNhcnZlZCByaXZlcmJlZCwgYW5kIG91dGVyIHZhbGxleSByaW0uXG4gICAqL1xuICBwdWJsaWMgZ2V0VGVycmFpbkhlaWdodCh4OiBudW1iZXIsIHo6IG51bWJlcik6IG51bWJlciB7XG4gICAgLy8gR2VudGxlIG9yZ2FuaWMgcm9sbGluZyBoaWxsc1xuICAgIGxldCBoID1cbiAgICAgIE1hdGguc2luKHggKiAwLjA0NSkgKiBNYXRoLmNvcyh6ICogMC4wNDUpICogMS4xNSArXG4gICAgICBNYXRoLnNpbih4ICogMC4xMSArIHogKiAwLjA3KSAqIDAuMzU7XG5cbiAgICAvLyBGbGF0dGVuIGtleSBnYW1lcGxheSBjbGVhcmluZ3Mgc21vb3RobHlcbiAgICBjb25zdCBmbGF0dGVuID0gKGN4OiBudW1iZXIsIGN6OiBudW1iZXIsIHI6IG51bWJlciwgdGFyZ2V0SDogbnVtYmVyKSA9PiB7XG4gICAgICBjb25zdCBkID0gTWF0aC5oeXBvdCh4IC0gY3gsIHogLSBjeik7XG4gICAgICBpZiAoZCA8IHIpIHtcbiAgICAgICAgY29uc3QgdCA9IDEgLSBkIC8gcjtcbiAgICAgICAgY29uc3Qgc21vb3RoID0gdCAqIHQgKiAoMyAtIDIgKiB0KTtcbiAgICAgICAgaCA9IGggKiAoMSAtIHNtb290aCkgKyB0YXJnZXRIICogc21vb3RoO1xuICAgICAgfVxuICAgIH07XG5cbiAgICBmbGF0dGVuKDAsIDQyLCAxMywgMC4yKTsgICAgICAgLy8gU3Bhd24gY2xlYXJpbmdcbiAgICBmbGF0dGVuKDIuNSwgMjUsIDExLCAwLjI1KTsgICAgLy8gRm94IHBhdGh3YXlcbiAgICBmbGF0dGVuKDE0LCA0LCAxMCwgMC4yNSk7ICAgICAgLy8gRm94IHR1bm5lbCBjb3JyaWRvclxuICAgIGZsYXR0ZW4oMTIsIC0xNiwgMTMsIDAuMyk7ICAgICAvLyBTdW5rZW4gUnVpbiBDb3VydHlhcmQgKEh1bWFuKVxuICAgIGZsYXR0ZW4oMCwgLTIyLCA5LCAwLjM1KTsgICAgICAvLyBTdG9uZSBicmlkZ2UgJiBnYXRlIGNyb3NzaW5nXG4gICAgZmxhdHRlbigtNiwgLTM5LCAxNCwgMC4zNSk7ICAgIC8vIEJhc2FsdCBHb3JnZSAoU3RvbmViYWNrKVxuICAgIGZsYXR0ZW4oLTE0LCAtNDgsIDgsIDAuNCk7ICAgICAvLyBDcmFja2VkIHdhbGwgcGFzc1xuICAgIGZsYXR0ZW4oLTE2LCAtNjYsIDE0LCAxLjEpOyAgICAvLyBFbGV2YXRlZCBTYW5jdHVhcnkgb2YgRWNob2VzXG5cbiAgICAvLyBDYXJ2ZSB0dXJxdW9pc2Ugcml2ZXIgY2hhbm5lbCBjdXJ2aW5nIHRocm91Z2ggeiA9IC0yMiAodW5kZXIgdGhlIGJyaWRnZSBhdCB4PTApXG4gICAgY29uc3Qgcml2ZXJaID0gLTIyICsgTWF0aC5zaW4oeCAqIDAuMDgpICogMy41O1xuICAgIGNvbnN0IGRpc3RSaXZlciA9IE1hdGguYWJzKHogLSByaXZlclopO1xuICAgIGNvbnN0IG9uQnJpZGdlID0gTWF0aC5hYnMoeCkgPCA0LjIgJiYgTWF0aC5hYnMoeiArIDIyKSA8IDYuNTtcbiAgICBpZiAoZGlzdFJpdmVyIDwgNS41ICYmICFvbkJyaWRnZSkge1xuICAgICAgY29uc3QgdCA9IDEgLSBkaXN0Uml2ZXIgLyA1LjU7XG4gICAgICBoIC09IHQgKiB0ICogMS45O1xuICAgIH1cblxuICAgIC8vIE5hdHVyYWwgdmFsbGV5IG1vdW50YWluIHJpbSBhcm91bmQgcGxheWFibGUgYm91bmRzIChyYWRpdXMgfjc2bSlcbiAgICBjb25zdCByYWRpYWwgPSBNYXRoLmh5cG90KHggKiAwLjk1LCAoeiArIDEyKSAqIDAuNzgpO1xuICAgIGlmIChyYWRpYWwgPiA1OCkge1xuICAgICAgY29uc3QgcmltID0gKHJhZGlhbCAtIDU4KSAvIDIyO1xuICAgICAgaCArPSByaW0gKiByaW0gKiAxMS41O1xuICAgIH1cblxuICAgIHJldHVybiBoO1xuICB9XG5cbiAgcHJpdmF0ZSBidWlsZFRlcnJhaW4oKTogdm9pZCB7XG4gICAgY29uc3Qgc2l6ZSA9IDE4MDtcbiAgICBjb25zdCBzZWdzID0gMTI4O1xuICAgIGNvbnN0IGdlbyA9IG5ldyBUSFJFRS5QbGFuZUdlb21ldHJ5KHNpemUsIHNpemUsIHNlZ3MsIHNlZ3MpO1xuICAgIGdlby5yb3RhdGVYKC1NYXRoLlBJIC8gMik7XG5cbiAgICBjb25zdCBwb3MgPSBnZW8uYXR0cmlidXRlcy5wb3NpdGlvbjtcbiAgICBjb25zdCBjb2xvcnMgPSBuZXcgRmxvYXQzMkFycmF5KHBvcy5jb3VudCAqIDMpO1xuICAgIGNvbnN0IGNvbCA9IG5ldyBUSFJFRS5Db2xvcigpO1xuXG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBwb3MuY291bnQ7IGkrKykge1xuICAgICAgY29uc3QgeCA9IHBvcy5nZXRYKGkpO1xuICAgICAgY29uc3QgeiA9IHBvcy5nZXRaKGkpO1xuICAgICAgY29uc3QgeSA9IHRoaXMuZ2V0VGVycmFpbkhlaWdodCh4LCB6KTtcbiAgICAgIHBvcy5zZXRZKGksIHkpO1xuXG4gICAgICAvLyBTdWJ0bGUgYmlvbWUgdmVydGV4IHRpbnRpbmcgKGVtZXJhbGQgbWVhZG93LCBtb3NzeSBzdG9uZSBwYXRoLCBzYW5keSByaXZlcmJhbmspXG4gICAgICBpZiAoeSA8IC0wLjM1KSB7XG4gICAgICAgIGNvbC5zZXRSR0IoMC42MiwgMC43MiwgMC42NSk7IC8vIHdldCByaXZlcmJhbmtcbiAgICAgIH0gZWxzZSBpZiAoeSA+IDMuNSkge1xuICAgICAgICBjb2wuc2V0UkdCKDAuNTYsIDAuNjIsIDAuNTQpOyAvLyByb2NreSB2YWxsZXkgY2xpZmZzXG4gICAgICB9IGVsc2Uge1xuICAgICAgICBjb25zdCBwYXRoRGlzdCA9IE1hdGgubWluKFxuICAgICAgICAgIE1hdGguYWJzKHggLSAxLjUpICogKHogPiA2ICYmIHogPCA0NCA/IDEgOiA5KSxcbiAgICAgICAgICBNYXRoLmFicyh4IC0gMTQpICogKHogPiAtMTggJiYgeiA8IDE2ID8gMSA6IDkpLFxuICAgICAgICAgIE1hdGguYWJzKHogKyAyMikgKiAoeCA+IC04ICYmIHggPCAxNCA/IDEgOiA5KVxuICAgICAgICApO1xuICAgICAgICBpZiAocGF0aERpc3QgPCAyLjgpIHtcbiAgICAgICAgICBjb2wuc2V0UkdCKDAuOTUsIDAuOTAsIDAuNzYpOyAvLyB3YXJtIHN1bmxpdCBkaXJ0IHRyYWlsXG4gICAgICAgIH0gZWxzZSB7XG4gICAgICAgICAgY29sLnNldFJHQigwLjg0LCAwLjk2LCAwLjg0KTsgLy8gbHVzaCBlbWVyYWxkIHZhbGxleSBncmFzc1xuICAgICAgICB9XG4gICAgICB9XG4gICAgICBjb2xvcnNbaSAqIDNdID0gY29sLnI7XG4gICAgICBjb2xvcnNbaSAqIDMgKyAxXSA9IGNvbC5nO1xuICAgICAgY29sb3JzW2kgKiAzICsgMl0gPSBjb2wuYjtcbiAgICB9XG5cbiAgICBnZW8uc2V0QXR0cmlidXRlKCdjb2xvcicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUoY29sb3JzLCAzKSk7XG4gICAgZ2VvLmNvbXB1dGVWZXJ0ZXhOb3JtYWxzKCk7XG4gICAgaWYgKHR5cGVvZiBnZW8uY29tcHV0ZUJvdW5kc1RyZWUgPT09ICdmdW5jdGlvbicpIHtcbiAgICAgIGdlby5jb21wdXRlQm91bmRzVHJlZSgpO1xuICAgIH1cblxuICAgIGNvbnN0IG1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHRoaXMuZ3Jhc3NUZXgsXG4gICAgICB2ZXJ0ZXhDb2xvcnM6IHRydWUsXG4gICAgICByb3VnaG5lc3M6IDAuOTIsXG4gICAgICBtZXRhbG5lc3M6IDAuMCxcbiAgICB9KTtcbiAgICBjb25zdCB0ZXJyYWluID0gbmV3IFRIUkVFLk1lc2goZ2VvLCBtYXQpO1xuICAgIHRlcnJhaW4ucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ncm91cC5hZGQodGVycmFpbik7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaCh0ZXJyYWluKTtcbiAgfVxuXG4gIHByaXZhdGUgYnVpbGRSaXZlckFuZFdhdGVyZmFsbCgpOiB2b2lkIHtcbiAgICAvLyBSZWZsZWN0aXZlIHR1cnF1b2lzZSByaXZlciB3YXRlciBwbGFuZVxuICAgIGNvbnN0IHdhdGVyR2VvID0gbmV3IFRIUkVFLlBsYW5lR2VvbWV0cnkoMTQwLCAyNiwgMzIsIDgpO1xuICAgIHdhdGVyR2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcbiAgICBjb25zdCB3YXRlck1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHgyNmI4YjAsXG4gICAgICBlbWlzc2l2ZTogMHgwYTNkM2IsXG4gICAgICBlbWlzc2l2ZUludGVuc2l0eTogMC4zNSxcbiAgICAgIHJvdWdobmVzczogMC4xNCxcbiAgICAgIG1ldGFsbmVzczogMC4zNSxcbiAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgb3BhY2l0eTogMC44NCxcbiAgICB9KTtcbiAgICB0aGlzLndhdGVyTWVzaCA9IG5ldyBUSFJFRS5NZXNoKHdhdGVyR2VvLCB3YXRlck1hdCk7XG4gICAgdGhpcy53YXRlck1lc2gucG9zaXRpb24uc2V0KDAsIC0wLjQyLCAtMjIpO1xuICAgIHRoaXMud2F0ZXJNZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMud2F0ZXJNZXNoKTtcblxuICAgIC8vIFN0b25lIEJyaWRnZSBjcm9zc2luZyB0aGUgcml2ZXIgYXQgeD0wLCB6PS0yMlxuICAgIGNvbnN0IGJyaWRnZU1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHRoaXMuc3RvbmVUZXgsXG4gICAgICBjb2xvcjogMHhkMGNiYjgsXG4gICAgICByb3VnaG5lc3M6IDAuODUsXG4gICAgfSk7XG4gICAgY29uc3QgYnJpZGdlRGVjayA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSg2LjgsIDAuNywgMTEuNSksIGJyaWRnZU1hdCk7XG4gICAgYnJpZGdlRGVjay5wb3NpdGlvbi5zZXQoMCwgMC4wOCwgLTIyKTtcbiAgICBicmlkZ2VEZWNrLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIGJyaWRnZURlY2suY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ncm91cC5hZGQoYnJpZGdlRGVjayk7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaChicmlkZ2VEZWNrKTtcblxuICAgIC8vIExvdyBzdG9uZSBicmlkZ2UgcGFyYXBldHNcbiAgICBmb3IgKGNvbnN0IHN4IG9mIFstMy4xNSwgMy4xNV0pIHtcbiAgICAgIGNvbnN0IHBhcmFwZXQgPSBuZXcgVEhSRUUuTWVzaChuZXcgVEhSRUUuQm94R2VvbWV0cnkoMC40NSwgMC44NSwgMTEuNSksIGJyaWRnZU1hdCk7XG4gICAgICBwYXJhcGV0LnBvc2l0aW9uLnNldChzeCwgMC43NSwgLTIyKTtcbiAgICAgIHBhcmFwZXQuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgICBwYXJhcGV0LnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgICAgdGhpcy5ncm91cC5hZGQocGFyYXBldCk7XG4gICAgfVxuXG4gICAgLy8gU2NlbmljIFdhdGVyZmFsbCBjYXNjYWRpbmcgZG93biB0aGUgZWFzdGVybiBjbGlmZiBpbnRvIHRoZSByaXZlciBhdCAoLTI4LCB5LCAtMjIpXG4gICAgY29uc3Qgd2ZDbGlmZiA9IG5ldyBUSFJFRS5NZXNoKFxuICAgICAgbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoNC41LCA2LjIsIDE0LCA5KSxcbiAgICAgIG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7IG1hcDogdGhpcy5zdG9uZVRleCwgY29sb3I6IDB4N2I4Mjc4LCByb3VnaG5lc3M6IDAuOTIgfSlcbiAgICApO1xuICAgIHdmQ2xpZmYucG9zaXRpb24uc2V0KC0yOCwgNS41LCAtMjMpO1xuICAgIHdmQ2xpZmYuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgd2ZDbGlmZi5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLmdyb3VwLmFkZCh3ZkNsaWZmKTtcblxuICAgIGNvbnN0IHdmU2hlZXQgPSBuZXcgVEhSRUUuTWVzaChcbiAgICAgIG5ldyBUSFJFRS5QbGFuZUdlb21ldHJ5KDQuMiwgMTIuNSksXG4gICAgICBuZXcgVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWwoe1xuICAgICAgICBjb2xvcjogMHg3ZGY1ZWUsXG4gICAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgICBvcGFjaXR5OiAwLjYyLFxuICAgICAgICBzaWRlOiBUSFJFRS5Eb3VibGVTaWRlLFxuICAgICAgfSlcbiAgICApO1xuICAgIHdmU2hlZXQucG9zaXRpb24uc2V0KC0yNC4yLCA1LjIsIC0yMik7XG4gICAgd2ZTaGVldC5yb3RhdGlvbi55ID0gTWF0aC5QSSAqIDAuNDg7XG4gICAgdGhpcy5ncm91cC5hZGQod2ZTaGVldCk7XG5cbiAgICAvLyBXYXRlcmZhbGwgbWlzdCBwYXJ0aWNsZXNcbiAgICBjb25zdCBjb3VudCA9IDQ4O1xuICAgIGNvbnN0IGFyciA9IG5ldyBGbG9hdDMyQXJyYXkoY291bnQgKiAzKTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IGNvdW50OyBpKyspIHtcbiAgICAgIGFycltpICogM10gPSAtMjQgKyAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiA0LjU7XG4gICAgICBhcnJbaSAqIDMgKyAxXSA9IE1hdGgucmFuZG9tKCkgKiAxMTtcbiAgICAgIGFycltpICogMyArIDJdID0gLTIyICsgKE1hdGgucmFuZG9tKCkgLSAwLjUpICogNC41O1xuICAgIH1cbiAgICBjb25zdCBtaXN0R2VvID0gbmV3IFRIUkVFLkJ1ZmZlckdlb21ldHJ5KCk7XG4gICAgbWlzdEdlby5zZXRBdHRyaWJ1dGUoJ3Bvc2l0aW9uJywgbmV3IFRIUkVFLkJ1ZmZlckF0dHJpYnV0ZShhcnIsIDMpKTtcbiAgICBjb25zdCBtaXN0TWF0ID0gbmV3IFRIUkVFLlBvaW50c01hdGVyaWFsKHtcbiAgICAgIGNvbG9yOiAweGRmZmVmOSxcbiAgICAgIHNpemU6IDAuODUsXG4gICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgIG9wYWNpdHk6IDAuNTUsXG4gICAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICB9KTtcbiAgICB0aGlzLndhdGVyZmFsbFBhcnRpY2xlcyA9IG5ldyBUSFJFRS5Qb2ludHMobWlzdEdlbywgbWlzdE1hdCk7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy53YXRlcmZhbGxQYXJ0aWNsZXMpO1xuICB9XG5cbiAgLyoqXG4gICAqIFN0YWdlIDE6IE5hdHVyYWwgUm9jayBSaWRnZSBkaXZpZGluZyBTb3V0aGVybiBGb3Jlc3QgZnJvbSBTdW5rZW4gUnVpbiBDb3VydHlhcmQsXG4gICAqIHBpZXJjZWQgT05MWSBieSBhIGxvdyBtb3NzeSBGb3ggQnVycm93IFR1bm5lbCBhdCB4PTE0LCB6PTQgKGhlaWdodCAxLjE1bSkuXG4gICAqL1xuICBwcml2YXRlIGJ1aWxkU3RhZ2UxRm94VHVubmVsKCk6IHZvaWQge1xuICAgIGNvbnN0IHJvY2tNYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgbWFwOiB0aGlzLnN0b25lVGV4LFxuICAgICAgY29sb3I6IDB4N2U4NTc3LFxuICAgICAgcm91Z2huZXNzOiAwLjksXG4gICAgfSk7XG4gICAgY29uc3QgdmluZU1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHgyNjVjMzIsXG4gICAgICByb3VnaG5lc3M6IDAuODUsXG4gICAgfSk7XG5cbiAgICAvLyBMZWZ0IGNsaWZmIHJpZGdlICh4IGZyb20gLTQ2IHRvIDExLjQgYXQgej00KVxuICAgIGNvbnN0IGxlZnRXYWxsID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDU3LCA2LjIsIDQuNiksIHJvY2tNYXQpO1xuICAgIGxlZnRXYWxsLnBvc2l0aW9uLnNldCgtMTcuMywgMy4wLCA0KTtcbiAgICBsZWZ0V2FsbC5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICBsZWZ0V2FsbC5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLmdyb3VwLmFkZChsZWZ0V2FsbCk7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaChsZWZ0V2FsbCk7XG4gICAgdGhpcy5ib3hDb2xsaWRlcnMucHVzaCh7XG4gICAgICBpZDogJ3JpZGdlX2xlZnQnLFxuICAgICAgbWluWDogLTQ2LFxuICAgICAgbWF4WDogMTEuNCxcbiAgICAgIG1pblk6IC0yLFxuICAgICAgbWF4WTogOCxcbiAgICAgIG1pblo6IDEuNSxcbiAgICAgIG1heFo6IDYuNSxcbiAgICAgIGFjdGl2ZTogdHJ1ZSxcbiAgICAgIGJsb2Nrc0VjaG86IHRydWUsXG4gICAgfSk7XG5cbiAgICAvLyBSaWdodCBjbGlmZiByaWRnZSAoeCBmcm9tIDE2LjYgdG8gNDggYXQgej00KVxuICAgIGNvbnN0IHJpZ2h0V2FsbCA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgzMS40LCA2LjIsIDQuNiksIHJvY2tNYXQpO1xuICAgIHJpZ2h0V2FsbC5wb3NpdGlvbi5zZXQoMzIuMywgMy4wLCA0KTtcbiAgICByaWdodFdhbGwuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgcmlnaHRXYWxsLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHJpZ2h0V2FsbCk7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaChyaWdodFdhbGwpO1xuICAgIHRoaXMuYm94Q29sbGlkZXJzLnB1c2goe1xuICAgICAgaWQ6ICdyaWRnZV9yaWdodCcsXG4gICAgICBtaW5YOiAxNi42LFxuICAgICAgbWF4WDogNDgsXG4gICAgICBtaW5ZOiAtMixcbiAgICAgIG1heFk6IDgsXG4gICAgICBtaW5aOiAxLjUsXG4gICAgICBtYXhaOiA2LjUsXG4gICAgICBhY3RpdmU6IHRydWUsXG4gICAgICBibG9ja3NFY2hvOiB0cnVlLFxuICAgIH0pO1xuXG4gICAgLy8gTG93IFJvY2sgQXJjaCAvIFVuZGVyZ3Jvd3RoIFJvb2Ygb3ZlciB0aGUgRm94IFR1bm5lbCAoeDogMTEuNC4uMTYuNiwgejogMS41Li42LjUsIGNsZWFyIGhlaWdodCA9IDEuMjVtISlcbiAgICBjb25zdCB0dW5uZWxSb29mID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDYuMCwgNC41LCA1LjIpLCByb2NrTWF0KTtcbiAgICB0dW5uZWxSb29mLnBvc2l0aW9uLnNldCgxNC4wLCAzLjY1LCA0LjApOyAvLyBCb3R0b20gaXMgYXQgeSA9IDEuNDBtIChhYm92ZSB0ZXJyYWluIDAuMjUgLT4gfjEuMTVtIGNsZWFyYW5jZSlcbiAgICB0dW5uZWxSb29mLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgIHR1bm5lbFJvb2YucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ncm91cC5hZGQodHVubmVsUm9vZik7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaCh0dW5uZWxSb29mKTtcblxuICAgIC8vIERlY29yYXRpdmUgbW9zc3kgYnJhbWJsZSB2aW5lcyBmcmFtaW5nIHRoZSBsb3cgdHVubmVsIG9wZW5pbmdcbiAgICBjb25zdCB2aW5lVHJpbSA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSg1LjYsIDAuNDUsIDUuNCksIHZpbmVNYXQpO1xuICAgIHZpbmVUcmltLnBvc2l0aW9uLnNldCgxNC4wLCAxLjQ1LCA0LjApO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHZpbmVUcmltKTtcblxuICAgIC8vIExvdy1jZWlsaW5nIGNvbGxpZGVyOiBGb3ggKGhlaWdodCAwLjg1KSBzbGlwcyByaWdodCB0aHJvdWdoOyBIdW1hbiAoMS44KSwgU3RvbmViYWNrICgyLjQ1KSwgYW5kIEVjaG8gKDEuNDUpIGNhbm5vdCFcbiAgICB0aGlzLmJveENvbGxpZGVycy5wdXNoKHtcbiAgICAgIGlkOiAnZm94X3R1bm5lbF9sb3dfY2VpbGluZycsXG4gICAgICBtaW5YOiAxMS40LFxuICAgICAgbWF4WDogMTYuNixcbiAgICAgIG1pblk6IC0yLFxuICAgICAgbWF4WTogOCxcbiAgICAgIG1pblo6IDEuNSxcbiAgICAgIG1heFo6IDYuNSxcbiAgICAgIGFjdGl2ZTogdHJ1ZSxcbiAgICAgIGNlaWxpbmdIZWlnaHQ6IDEuMTUsXG4gICAgICBibG9ja3NFY2hvOiB0cnVlLFxuICAgIH0pO1xuXG4gICAgLy8gQWxzbyBhZGQgZmxhbmtpbmcgcmlkZ2UgYm91bGRlcnMgc28gaXQgbG9va3MgbmF0dXJhbCBhbmQgc2N1bHB0ZWRcbiAgICBjb25zdCBib3VsZGVyQ29vcmRzID0gW1xuICAgICAgWy04LCA0LjUsIDMuMl0sIFsyLCAzLjgsIDMuNl0sIFs4LjgsIDQuMiwgMi44XSwgWzE5LjIsIDQuMiwgMi45XSwgWzI1LCA0LjgsIDMuNF0sXG4gICAgXTtcbiAgICBmb3IgKGNvbnN0IFtieCwgYnosIGJyXSBvZiBib3VsZGVyQ29vcmRzKSB7XG4gICAgICBjb25zdCBiID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkRvZGVjYWhlZHJvbkdlb21ldHJ5KGJyLCAxKSwgcm9ja01hdCk7XG4gICAgICBiLnBvc2l0aW9uLnNldChieCwgdGhpcy5nZXRUZXJyYWluSGVpZ2h0KGJ4LCBieikgKyBiciAqIDAuNDUsIGJ6KTtcbiAgICAgIGIuc2NhbGUuc2V0KDEuMiwgMC45LCAxLjApO1xuICAgICAgYi5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICAgIGIucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgICB0aGlzLmdyb3VwLmFkZChiKTtcbiAgICB9XG4gIH1cblxuICAvKipcbiAgICogU3RhZ2UgMjogQW5jaWVudCBTZWFsZWQgU3RvbmUgR2F0ZSBibG9ja2luZyB0aGUgcml2ZXIgYnJpZGdlIGF0ICgwLCB5LCAtMjIpXG4gICAqIGFuZCBBbmNpZW50IFJ1bmUgUGVkZXN0YWwgYXQgKDkuMiwgeSwgLTE4LjUpIHRoYXQgb25seSBIdW1hbiBTY291dCBjYW4gYWN0aXZhdGUuXG4gICAqL1xuICBwcml2YXRlIGJ1aWxkU3RhZ2UyUnVpbkdhdGUoKTogdm9pZCB7XG4gICAgY29uc3Qgc3RvbmVNYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgbWFwOiB0aGlzLnN0b25lVGV4LFxuICAgICAgY29sb3I6IDB4YzJiZWFlLFxuICAgICAgcm91Z2huZXNzOiAwLjg2LFxuICAgIH0pO1xuXG4gICAgLy8gUml2ZXJiYW5rIGFuY2llbnQgYmFycmllciB3YWxscyBmbGFua2luZyB0aGUgYnJpZGdlIHNvIHBsYXllciBtdXN0IG9wZW4gdGhlIGdhdGVcbiAgICBjb25zdCB3YWxsTGVmdCA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSgzNiwgNS41LCAyLjQpLCBzdG9uZU1hdCk7XG4gICAgd2FsbExlZnQucG9zaXRpb24uc2V0KC0yMS41LCAyLjYsIC0yMik7XG4gICAgd2FsbExlZnQuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgd2FsbExlZnQucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ncm91cC5hZGQod2FsbExlZnQpO1xuICAgIHRoaXMuY2FtZXJhUmF5TWVzaGVzLnB1c2god2FsbExlZnQpO1xuICAgIHRoaXMuYm94Q29sbGlkZXJzLnB1c2goe1xuICAgICAgaWQ6ICdyaXZlcl93YWxsX2xlZnQnLFxuICAgICAgbWluWDogLTQwLFxuICAgICAgbWF4WDogLTMuNSxcbiAgICAgIG1pblk6IC0yLFxuICAgICAgbWF4WTogOCxcbiAgICAgIG1pblo6IC0yMy41LFxuICAgICAgbWF4WjogLTIwLjUsXG4gICAgICBhY3RpdmU6IHRydWUsXG4gICAgICBibG9ja3NFY2hvOiB0cnVlLFxuICAgIH0pO1xuXG4gICAgY29uc3Qgd2FsbFJpZ2h0ID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDM2LCA1LjUsIDIuNCksIHN0b25lTWF0KTtcbiAgICB3YWxsUmlnaHQucG9zaXRpb24uc2V0KDIxLjUsIDIuNiwgLTIyKTtcbiAgICB3YWxsUmlnaHQuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgd2FsbFJpZ2h0LnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHdhbGxSaWdodCk7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaCh3YWxsUmlnaHQpO1xuICAgIHRoaXMuYm94Q29sbGlkZXJzLnB1c2goe1xuICAgICAgaWQ6ICdyaXZlcl93YWxsX3JpZ2h0JyxcbiAgICAgIG1pblg6IDMuNSxcbiAgICAgIG1heFg6IDQwLFxuICAgICAgbWluWTogLTIsXG4gICAgICBtYXhZOiA4LFxuICAgICAgbWluWjogLTIzLjUsXG4gICAgICBtYXhaOiAtMjAuNSxcbiAgICAgIGFjdGl2ZTogdHJ1ZSxcbiAgICAgIGJsb2Nrc0VjaG86IHRydWUsXG4gICAgfSk7XG5cbiAgICAvLyBUaGUgU2VhbGVkIFN0b25lIEdhdGUgc2xhYiAoc2xpZGVzIHVwd2FyZCB3aGVuIEh1bWFuIGFjdGl2YXRlcyB0aGUgcnVuZSEpXG4gICAgY29uc3QgZ2F0ZU1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHRoaXMuc3RvbmVUZXgsXG4gICAgICBjb2xvcjogMHg5YWEzOWIsXG4gICAgICBlbWlzc2l2ZTogMHgxNjRhNDYsXG4gICAgICBlbWlzc2l2ZUludGVuc2l0eTogMC4zNSxcbiAgICAgIHJvdWdobmVzczogMC44MixcbiAgICB9KTtcbiAgICB0aGlzLmdhdGVNZXNoID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDcuMiwgNC44LCAxLjIpLCBnYXRlTWF0KTtcbiAgICB0aGlzLmdhdGVNZXNoLnBvc2l0aW9uLnNldCgwLCAyLjUsIC0yMik7XG4gICAgdGhpcy5nYXRlTWVzaC5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLmdhdGVNZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMuZ2F0ZU1lc2gpO1xuICAgIHRoaXMuY2FtZXJhUmF5TWVzaGVzLnB1c2godGhpcy5nYXRlTWVzaCk7XG5cbiAgICB0aGlzLmdhdGVDb2xsaWRlciA9IHtcbiAgICAgIGlkOiAnc2VhbGVkX3N0b25lX2dhdGUnLFxuICAgICAgbWluWDogLTMuNixcbiAgICAgIG1heFg6IDMuNixcbiAgICAgIG1pblk6IC0yLFxuICAgICAgbWF4WTogOCxcbiAgICAgIG1pblo6IC0yMy4xLFxuICAgICAgbWF4WjogLTIwLjksXG4gICAgICBhY3RpdmU6IHRydWUsXG4gICAgICBibG9ja3NFY2hvOiB0cnVlLFxuICAgIH07XG4gICAgdGhpcy5ib3hDb2xsaWRlcnMucHVzaCh0aGlzLmdhdGVDb2xsaWRlcik7XG5cbiAgICAvLyBBbmNpZW50IFJ1bmUgUGVkZXN0YWwgTWVjaGFuaXNtIGF0ICg5LjIsIHksIC0xOC41KVxuICAgIGNvbnN0IHB5ID0gdGhpcy5nZXRUZXJyYWluSGVpZ2h0KHRoaXMucnVuZVBlZGVzdGFsUG9zLngsIHRoaXMucnVuZVBlZGVzdGFsUG9zLnopO1xuICAgIHRoaXMucnVuZVBlZGVzdGFsUG9zLnkgPSBweTtcblxuICAgIGNvbnN0IHBlZEJhc2UgPSBuZXcgVEhSRUUuTWVzaChuZXcgVEhSRUUuQ3lsaW5kZXJHZW9tZXRyeSgwLjY1LCAwLjg4LCAxLjM1LCA4KSwgc3RvbmVNYXQpO1xuICAgIHBlZEJhc2UucG9zaXRpb24uc2V0KHRoaXMucnVuZVBlZGVzdGFsUG9zLngsIHB5ICsgMC42NywgdGhpcy5ydW5lUGVkZXN0YWxQb3Mueik7XG4gICAgcGVkQmFzZS5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICBwZWRCYXNlLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHBlZEJhc2UpO1xuXG4gICAgY29uc3QgY3J5c3RhbE1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHg2MmY3ZTQsXG4gICAgICBlbWlzc2l2ZTogMHgzNWUwY2MsXG4gICAgICBlbWlzc2l2ZUludGVuc2l0eTogMS40LFxuICAgICAgcm91Z2huZXNzOiAwLjIsXG4gICAgfSk7XG4gICAgdGhpcy5ydW5lQ3J5c3RhbCA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5PY3RhaGVkcm9uR2VvbWV0cnkoMC4zNiwgMCksIGNyeXN0YWxNYXQpO1xuICAgIHRoaXMucnVuZUNyeXN0YWwucG9zaXRpb24uc2V0KHRoaXMucnVuZVBlZGVzdGFsUG9zLngsIHB5ICsgMS44NSwgdGhpcy5ydW5lUGVkZXN0YWxQb3Mueik7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy5ydW5lQ3J5c3RhbCk7XG5cbiAgICB0aGlzLnJ1bmVMaWdodCA9IG5ldyBUSFJFRS5Qb2ludExpZ2h0KDB4NWVmMmRmLCAyLjgsIDksIDEuNik7XG4gICAgdGhpcy5ydW5lTGlnaHQucG9zaXRpb24uY29weSh0aGlzLnJ1bmVDcnlzdGFsLnBvc2l0aW9uKTtcbiAgICB0aGlzLmdyb3VwLmFkZCh0aGlzLnJ1bmVMaWdodCk7XG5cbiAgICB0aGlzLmN5bENvbGxpZGVycy5wdXNoKHsgeDogdGhpcy5ydW5lUGVkZXN0YWxQb3MueCwgejogdGhpcy5ydW5lUGVkZXN0YWxQb3MueiwgcmFkaXVzOiAwLjg1IH0pO1xuICB9XG5cbiAgLyoqXG4gICAqIFN0YWdlIDM6IEJhc2FsdCBHb3JnZSB3YWxsIHdpdGggYSBtYXNzaXZlIENyYWNrZWQgU3RvbmUgT2JzdHJ1Y3Rpb24gYXQgKC0xNCwgeSwgLTQ4KVxuICAgKiB0aGF0IE9OTFkgdGhlIFN0b25lYmFjaydzIEhlYXZ5IFNtYXNoIGNhbiBzaGF0dGVyLCBwbHVzIGEgcHVzaGFibGUgYm91bGRlciAmIHByZXNzdXJlIHBsYXRlLlxuICAgKi9cbiAgcHJpdmF0ZSBidWlsZFN0YWdlM0NyYWNrZWRXYWxsQW5kQm91bGRlcigpOiB2b2lkIHtcbiAgICBjb25zdCBjbGlmZk1hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHRoaXMuc3RvbmVUZXgsXG4gICAgICBjb2xvcjogMHg2ZjczNmUsXG4gICAgICByb3VnaG5lc3M6IDAuOTIsXG4gICAgfSk7XG5cbiAgICAvLyBGbGFua2luZyBiYXNhbHQgY2xpZmZzIGF0IHogPSAtNDhcbiAgICBjb25zdCBsZWZ0Q2xpZmYgPSBuZXcgVEhSRUUuTWVzaChuZXcgVEhSRUUuQm94R2VvbWV0cnkoMzQsIDcuMiwgNC4yKSwgY2xpZmZNYXQpO1xuICAgIGxlZnRDbGlmZi5wb3NpdGlvbi5zZXQoLTM0LjgsIDMuNSwgLTQ4KTtcbiAgICBsZWZ0Q2xpZmYuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgbGVmdENsaWZmLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKGxlZnRDbGlmZik7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaChsZWZ0Q2xpZmYpO1xuICAgIHRoaXMuYm94Q29sbGlkZXJzLnB1c2goe1xuICAgICAgaWQ6ICdnb3JnZV9sZWZ0JyxcbiAgICAgIG1pblg6IC01MixcbiAgICAgIG1heFg6IC0xNy44LFxuICAgICAgbWluWTogLTIsXG4gICAgICBtYXhZOiA5LFxuICAgICAgbWluWjogLTUwLjIsXG4gICAgICBtYXhaOiAtNDUuOCxcbiAgICAgIGFjdGl2ZTogdHJ1ZSxcbiAgICAgIGJsb2Nrc0VjaG86IHRydWUsXG4gICAgfSk7XG5cbiAgICBjb25zdCByaWdodENsaWZmID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDU2LCA3LjIsIDQuMiksIGNsaWZmTWF0KTtcbiAgICByaWdodENsaWZmLnBvc2l0aW9uLnNldCgxNy44LCAzLjUsIC00OCk7XG4gICAgcmlnaHRDbGlmZi5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICByaWdodENsaWZmLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgIHRoaXMuZ3JvdXAuYWRkKHJpZ2h0Q2xpZmYpO1xuICAgIHRoaXMuY2FtZXJhUmF5TWVzaGVzLnB1c2gocmlnaHRDbGlmZik7XG4gICAgdGhpcy5ib3hDb2xsaWRlcnMucHVzaCh7XG4gICAgICBpZDogJ2dvcmdlX3JpZ2h0JyxcbiAgICAgIG1pblg6IC0xMC4yLFxuICAgICAgbWF4WDogNDYsXG4gICAgICBtaW5ZOiAtMixcbiAgICAgIG1heFk6IDksXG4gICAgICBtaW5aOiAtNTAuMixcbiAgICAgIG1heFo6IC00NS44LFxuICAgICAgYWN0aXZlOiB0cnVlLFxuICAgICAgYmxvY2tzRWNobzogdHJ1ZSxcbiAgICB9KTtcblxuICAgIC8vIENyYWNrZWQgU3RvbmUgV2FsbCAoeDogLTE3LjguLi0xMC4yLCB6OiAtNDgpXG4gICAgY29uc3Qgd2FsbFkgPSB0aGlzLmdldFRlcnJhaW5IZWlnaHQoLTE0LCAtNDgpO1xuICAgIHRoaXMuY3JhY2tlZFdhbGxQb3MueSA9IHdhbGxZO1xuICAgIGNvbnN0IGNyYWNrZWRNYXQgPSBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgbWFwOiB0aGlzLnN0b25lVGV4LFxuICAgICAgY29sb3I6IDB4OWI5MjgyLFxuICAgICAgZW1pc3NpdmU6IDB4ZDk4NzMyLFxuICAgICAgZW1pc3NpdmVJbnRlbnNpdHk6IDAuMjUsXG4gICAgICByb3VnaG5lc3M6IDAuODgsXG4gICAgfSk7XG4gICAgY29uc3QgZmlzc3VyZU1hdCA9IG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7IGNvbG9yOiAweGZmYjg0ZCB9KTtcblxuICAgIC8vIEJ1aWxkIHdhbGwgZnJvbSBzdGFja2VkIGNyYWNrZWQgYmxvY2tzIHNvIGl0IHJlYWRzIHVubWlzdGFrYWJseSBhcyBkZXN0cnVjdGlibGVcbiAgICBjb25zdCBtYWluU2xhYiA9IG5ldyBUSFJFRS5NZXNoKG5ldyBUSFJFRS5Cb3hHZW9tZXRyeSg3LjYsIDUuMiwgMi4yKSwgY3JhY2tlZE1hdCk7XG4gICAgbWFpblNsYWIucG9zaXRpb24uc2V0KC0xNCwgd2FsbFkgKyAyLjYsIC00OCk7XG4gICAgbWFpblNsYWIuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgbWFpblNsYWIucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5jcmFja2VkV2FsbEdyb3VwLmFkZChtYWluU2xhYik7XG5cbiAgICAvLyBHbG93aW5nIGFtYmVyIGZyYWN0dXJlIHZlaW5zIGFjcm9zcyB0aGUgd2FsbCBmYWNlXG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCA1OyBpKyspIHtcbiAgICAgIGNvbnN0IGNyYWNrID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkJveEdlb21ldHJ5KDAuMTYsIDIuNCArIChpICUgMikgKiAwLjksIDIuMzIpLCBmaXNzdXJlTWF0KTtcbiAgICAgIGNyYWNrLnBvc2l0aW9uLnNldCgtMTYuMiArIGkgKiAxLjEsIHdhbGxZICsgMi4zICsgKGkgJSAyKSAqIDAuNCwgLTQ4KTtcbiAgICAgIGNyYWNrLnJvdGF0aW9uLnogPSAoaSAlIDIgPT09IDAgPyAxIDogLTEpICogMC4yODtcbiAgICAgIHRoaXMuY3JhY2tlZFdhbGxHcm91cC5hZGQoY3JhY2spO1xuICAgIH1cblxuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMuY3JhY2tlZFdhbGxHcm91cCk7XG4gICAgdGhpcy5jYW1lcmFSYXlNZXNoZXMucHVzaChtYWluU2xhYik7XG5cbiAgICB0aGlzLmNyYWNrZWRXYWxsQ29sbGlkZXIgPSB7XG4gICAgICBpZDogJ2NyYWNrZWRfc3RvbmVfd2FsbCcsXG4gICAgICBtaW5YOiAtMTcuOSxcbiAgICAgIG1heFg6IC0xMC4xLFxuICAgICAgbWluWTogLTIsXG4gICAgICBtYXhZOiA5LFxuICAgICAgbWluWjogLTQ5LjUsXG4gICAgICBtYXhaOiAtNDYuNSxcbiAgICAgIGFjdGl2ZTogdHJ1ZSxcbiAgICAgIGJsb2Nrc0VjaG86IHRydWUsXG4gICAgfTtcbiAgICB0aGlzLmJveENvbGxpZGVycy5wdXNoKHRoaXMuY3JhY2tlZFdhbGxDb2xsaWRlcik7XG5cbiAgICAvLyBQdXNoYWJsZSBNb3NzeSBCb3VsZGVyICsgSGVhdnkgUHJlc3N1cmUgUGxhdGUgaW4gdGhlIEJhc2FsdCBHb3JnZVxuICAgIGNvbnN0IGJ5ID0gdGhpcy5nZXRUZXJyYWluSGVpZ2h0KHRoaXMuYm91bGRlclBvcy54LCB0aGlzLmJvdWxkZXJQb3Mueik7XG4gICAgdGhpcy5ib3VsZGVyUG9zLnkgPSBieSArIDEuMDU7XG4gICAgdGhpcy5ib3VsZGVyTWVzaCA9IG5ldyBUSFJFRS5NZXNoKFxuICAgICAgbmV3IFRIUkVFLkRvZGVjYWhlZHJvbkdlb21ldHJ5KDEuMSwgMSksXG4gICAgICBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoeyBtYXA6IHRoaXMuc3RvbmVUZXgsIGNvbG9yOiAweDg2OTQ4MCwgcm91Z2huZXNzOiAwLjkgfSlcbiAgICApO1xuICAgIHRoaXMuYm91bGRlck1lc2gucG9zaXRpb24uY29weSh0aGlzLmJvdWxkZXJQb3MpO1xuICAgIHRoaXMuYm91bGRlck1lc2guY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ib3VsZGVyTWVzaC5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICB0aGlzLmdyb3VwLmFkZCh0aGlzLmJvdWxkZXJNZXNoKTtcblxuICAgIGNvbnN0IHB5ID0gdGhpcy5nZXRUZXJyYWluSGVpZ2h0KHRoaXMucHJlc3N1cmVQbGF0ZVBvcy54LCB0aGlzLnByZXNzdXJlUGxhdGVQb3Mueik7XG4gICAgdGhpcy5wcmVzc3VyZVBsYXRlUG9zLnkgPSBweTtcbiAgICB0aGlzLnBsYXRlTWVzaCA9IG5ldyBUSFJFRS5NZXNoKFxuICAgICAgbmV3IFRIUkVFLkN5bGluZGVyR2VvbWV0cnkoMS41LCAxLjY1LCAwLjI0LCAxNiksXG4gICAgICBuZXcgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwoe1xuICAgICAgICBjb2xvcjogMHg1YzY4NjIsXG4gICAgICAgIGVtaXNzaXZlOiAweDFjNGE0NixcbiAgICAgICAgZW1pc3NpdmVJbnRlbnNpdHk6IDAuNCxcbiAgICAgICAgcm91Z2huZXNzOiAwLjc1LFxuICAgICAgfSlcbiAgICApO1xuICAgIHRoaXMucGxhdGVNZXNoLnBvc2l0aW9uLnNldCh0aGlzLnByZXNzdXJlUGxhdGVQb3MueCwgcHkgKyAwLjEyLCB0aGlzLnByZXNzdXJlUGxhdGVQb3Mueik7XG4gICAgdGhpcy5wbGF0ZU1lc2gucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy5wbGF0ZU1lc2gpO1xuICB9XG5cbiAgLyoqXG4gICAqIEhpZGRlbiBTY2VudCBUcmFpbCBmcm9tIHRoZSBGb3gncyBjbGVhcmluZyB0aHJvdWdoIHRoZSBMb3cgRm94IFR1bm5lbCBpbnRvIHRoZSBTdW5rZW4gUnVpbiBDb3VydHlhcmQuXG4gICAqL1xuICBwcml2YXRlIGJ1aWxkU2NlbnRUcmFpbCgpOiB2b2lkIHtcbiAgICBjb25zdCB3YXlwb2ludHM6IEFycmF5PFtudW1iZXIsIG51bWJlcl0+ID0gW1xuICAgICAgWzMsIDI0XSwgWzUuNSwgMjAuNV0sIFs4LjUsIDE3XSwgWzExLjUsIDEzLjVdLCBbMTMuOCwgMTAuMl0sXG4gICAgICBbMTQsIDddLCBbMTQsIDRdLCBbMTQsIDFdLCBbMTQsIC0yLjVdLCBbMTQsIC03XSwgWzE0LCAtMTJdLFxuICAgIF07XG4gICAgY29uc3QgZ2VvID0gbmV3IFRIUkVFLlNwaGVyZUdlb21ldHJ5KDAuMjgsIDEwLCA4KTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IHdheXBvaW50cy5sZW5ndGg7IGkrKykge1xuICAgICAgY29uc3QgW3d4LCB3el0gPSB3YXlwb2ludHNbaV07XG4gICAgICBjb25zdCB3eSA9IHRoaXMuZ2V0VGVycmFpbkhlaWdodCh3eCwgd3opICsgMC40NTtcbiAgICAgIGNvbnN0IG1hdCA9IG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7XG4gICAgICAgIGNvbG9yOiBpICUgMiA9PT0gMCA/IDB4ZjVkNDZlIDogMHg1ZWYyZGYsXG4gICAgICAgIHRyYW5zcGFyZW50OiB0cnVlLFxuICAgICAgICBvcGFjaXR5OiAwLjAsXG4gICAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgICBkZXB0aFdyaXRlOiBmYWxzZSxcbiAgICAgIH0pO1xuICAgICAgY29uc3Qgb3JiID0gbmV3IFRIUkVFLk1lc2goZ2VvLCBtYXQpO1xuICAgICAgb3JiLnBvc2l0aW9uLnNldCh3eCwgd3ksIHd6KTtcbiAgICAgIHRoaXMuc2NlbnRHcm91cC5hZGQob3JiKTtcbiAgICAgIHRoaXMuc2NlbnROb2Rlcy5wdXNoKG9yYik7XG4gICAgfVxuICAgIHRoaXMuZ3JvdXAuYWRkKHRoaXMuc2NlbnRHcm91cCk7XG4gIH1cblxuICBwcml2YXRlIGJ1aWxkQXRtb3NwaGVyaWNNb3RlcygpOiB2b2lkIHtcbiAgICBjb25zdCBjb3VudCA9IDE2MDtcbiAgICBjb25zdCBhcnIgPSBuZXcgRmxvYXQzMkFycmF5KGNvdW50ICogMyk7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCBjb3VudDsgaSsrKSB7XG4gICAgICBhcnJbaSAqIDNdID0gKE1hdGgucmFuZG9tKCkgLSAwLjUpICogMTEwO1xuICAgICAgYXJyW2kgKiAzICsgMV0gPSAwLjggKyBNYXRoLnJhbmRvbSgpICogOS4wO1xuICAgICAgYXJyW2kgKiAzICsgMl0gPSAtNzAgKyBNYXRoLnJhbmRvbSgpICogMTIwO1xuICAgIH1cbiAgICBjb25zdCBnZW8gPSBuZXcgVEhSRUUuQnVmZmVyR2VvbWV0cnkoKTtcbiAgICBnZW8uc2V0QXR0cmlidXRlKCdwb3NpdGlvbicsIG5ldyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGUoYXJyLCAzKSk7XG4gICAgY29uc3QgbWF0ID0gbmV3IFRIUkVFLlBvaW50c01hdGVyaWFsKHtcbiAgICAgIGNvbG9yOiAweGY3ZWJhZSxcbiAgICAgIHNpemU6IDAuMjQsXG4gICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgIG9wYWNpdHk6IDAuNTUsXG4gICAgICBibGVuZGluZzogVEhSRUUuQWRkaXRpdmVCbGVuZGluZyxcbiAgICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgIH0pO1xuICAgIHRoaXMuZm9yZXN0TW90ZXMgPSBuZXcgVEhSRUUuUG9pbnRzKGdlbywgbWF0KTtcbiAgICB0aGlzLmdyb3VwLmFkZCh0aGlzLmZvcmVzdE1vdGVzKTtcbiAgfVxuXG4gIHByaXZhdGUgYnVpbGRTaG9ja3dhdmVSaW5nKCk6IHZvaWQge1xuICAgIGNvbnN0IGdlbyA9IG5ldyBUSFJFRS5SaW5nR2VvbWV0cnkoMC41LCAxLjI1LCAzMik7XG4gICAgZ2VvLnJvdGF0ZVgoLU1hdGguUEkgLyAyKTtcbiAgICBjb25zdCBtYXQgPSBuZXcgVEhSRUUuTWVzaEJhc2ljTWF0ZXJpYWwoe1xuICAgICAgY29sb3I6IDB4ZmZkMTdhLFxuICAgICAgdHJhbnNwYXJlbnQ6IHRydWUsXG4gICAgICBvcGFjaXR5OiAwLFxuICAgICAgc2lkZTogVEhSRUUuRG91YmxlU2lkZSxcbiAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgZGVwdGhXcml0ZTogZmFsc2UsXG4gICAgfSk7XG4gICAgdGhpcy5zaG9ja3dhdmVSaW5nID0gbmV3IFRIUkVFLk1lc2goZ2VvLCBtYXQpO1xuICAgIHRoaXMuc2hvY2t3YXZlUmluZy52aXNpYmxlID0gZmFsc2U7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy5zaG9ja3dhdmVSaW5nKTtcbiAgfVxuXG4gIC8qKlxuICAgKiBMb2FkcyBCbGVuZGVyIC5nbGIgZW52aXJvbm1lbnQgbW9kZWxzIChpbnN0YW5jZWQgZm9yZXN0IHRyZWVzLCBhbmNpZW50IGFyY2hlcywgYXdha2VuaW5nIHNhbmN0dWFyeSkuXG4gICAqL1xuICBwdWJsaWMgYXN5bmMgbG9hZEVudmlyb25tZW50TW9kZWxzKGxvYWRlcjogR0xURkxvYWRlcik6IFByb21pc2U8dm9pZD4ge1xuICAgIGNvbnN0IFt0cmVlR2x0ZiwgYXJjaEdsdGYsIHNhbmN0dWFyeUdsdGZdID0gYXdhaXQgUHJvbWlzZS5hbGwoW1xuICAgICAgbG9hZGVyLmxvYWRBc3luYygnYXNzZXRzL21vZGVscy9hbmNpZW50X3RyZWUuZ2xiJyksXG4gICAgICBsb2FkZXIubG9hZEFzeW5jKCdhc3NldHMvbW9kZWxzL3J1aW5fYXJjaC5nbGInKSxcbiAgICAgIGxvYWRlci5sb2FkQXN5bmMoJ2Fzc2V0cy9tb2RlbHMvc2FuY3R1YXJ5LmdsYicpLFxuICAgIF0pO1xuXG4gICAgLy8gMS4gUGxhY2UgYW5jaWVudCBmb3Jlc3QgdHJlZXMgZnJhbWluZyB0aGUgdmFsbGV5IChrZWVwaW5nIHNwYXduIHNpZ2h0bGluZXMgJiBwYXRocyBvcGVuISlcbiAgICBjb25zdCB0cmVlVGVtcGxhdGUgPSB0cmVlR2x0Zi5zY2VuZTtcbiAgICBjb25zdCB0cmVlUG9zaXRpb25zOiBBcnJheTxbbnVtYmVyLCBudW1iZXIsIG51bWJlcl0+ID0gW1xuICAgICAgLy8gU3Bhd24gY2xlYXJpbmcgYm9yZGVyICh1bm9ic3RydWN0ZWQgTm9ydGggdmlldyEpXG4gICAgICBbLTksIDQ0LCAxLjFdLCBbMTAsIDQzLCAxLjJdLCBbLTEzLCAzNiwgMS4wNV0sIFsxMywgMzUsIDEuMTVdLFxuICAgICAgWy04LCAyOCwgMS4yNV0sIFsxMSwgMjYsIDAuOTVdLCBbLTE1LCAyMiwgMS4zXSwgWzE4LCAyMSwgMS4xXSxcbiAgICAgIFstMTAsIDE0LCAxLjE1XSwgWzMsIDEzLCAwLjk1XSwgWzIyLCAxNCwgMS4yXSwgWy0xOCwgMTIsIDEuM10sXG4gICAgICAvLyBTdW5rZW4gUnVpbiBDb3VydHlhcmQgYm9yZGVyXG4gICAgICBbMjQsIC00LCAxLjE1XSwgWzI1LCAtMTQsIDEuMjVdLCBbMjAsIC0yMCwgMS4wXSwgWzUsIC02LCAwLjldLFxuICAgICAgWy05LCAtOCwgMS4yXSwgWy0xNywgLTEyLCAxLjNdLFxuICAgICAgLy8gQmFzYWx0IEdvcmdlICYgUml2ZXJiYW5rXG4gICAgICBbMTQsIC0zMCwgMS4yXSwgWzksIC0zNywgMS4xXSwgWzQsIC00NCwgMS4yNV0sIFstMTgsIC0zMiwgMS4xNV0sXG4gICAgICBbLTIzLCAtNDEsIDEuM10sIFstMjgsIC0zMywgMS4xXSxcbiAgICAgIC8vIFNhbmN0dWFyeSBncm92ZVxuICAgICAgWy0yOCwgLTYyLCAxLjJdLCBbLTI3LCAtNzMsIDEuM10sIFstNCwgLTYxLCAxLjE1XSwgWy01LCAtNzIsIDEuMl0sXG4gICAgICBbLTE2LCAtNzksIDEuMzVdLFxuICAgICAgLy8gT3V0ZXIgbHVzaCBmb3Jlc3QgY2Fub3B5IHJpbmdcbiAgICAgIFstMjYsIDM0LCAxLjRdLCBbMjYsIDMyLCAxLjM1XSwgWy0yOCwgMTYsIDEuNF0sIFsyOSwgOCwgMS4zXSxcbiAgICAgIFszMCwgLTI4LCAxLjRdLCBbLTMyLCAtNTIsIDEuMzVdLCBbMTIsIC01NiwgMS4zXSwgWzAsIC03NiwgMS4zNV0sXG4gICAgXTtcblxuICAgIGZvciAobGV0IGkgPSAwOyBpIDwgdHJlZVBvc2l0aW9ucy5sZW5ndGg7IGkrKykge1xuICAgICAgY29uc3QgW3R4LCB0eiwgc2NhbGVdID0gdHJlZVBvc2l0aW9uc1tpXTtcbiAgICAgIGNvbnN0IGNsb25lID0gdHJlZVRlbXBsYXRlLmNsb25lKHRydWUpO1xuICAgICAgY29uc3QgdHkgPSB0aGlzLmdldFRlcnJhaW5IZWlnaHQodHgsIHR6KTtcbiAgICAgIGNsb25lLnBvc2l0aW9uLnNldCh0eCwgdHkgLSAwLjE1LCB0eik7XG4gICAgICBjbG9uZS5zY2FsZS5zZXRTY2FsYXIoc2NhbGUpO1xuICAgICAgY2xvbmUucm90YXRpb24ueSA9IChpICogMi4zOTk5NikgJSAoTWF0aC5QSSAqIDIpO1xuICAgICAgY2xvbmUudHJhdmVyc2UoKGMpID0+IHtcbiAgICAgICAgaWYgKChjIGFzIFRIUkVFLk1lc2gpLmlzTWVzaCkge1xuICAgICAgICAgIGMuY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgICAgICAgYy5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICAgICAgfVxuICAgICAgfSk7XG4gICAgICB0aGlzLmdyb3VwLmFkZChjbG9uZSk7XG4gICAgICB0aGlzLmN5bENvbGxpZGVycy5wdXNoKHsgeDogdHgsIHo6IHR6LCByYWRpdXM6IDAuNjUgKiBzY2FsZSB9KTtcbiAgICB9XG5cbiAgICAvLyAyLiBQbGFjZSBSdWluIEFyY2h3YXlzIGFzIGhlcm9pYyBzaWdodGxpbmUgbGFuZG1hcmtzXG4gICAgY29uc3QgYXJjaFNwb3RzOiBBcnJheTxbbnVtYmVyLCBudW1iZXIsIG51bWJlcl0+ID0gW1xuICAgICAgWzEuMiwgMzEsIDAuMDhdLCAgICAgIC8vIEZyYW1pbmcgdGhlIG9wZW5pbmcgc2lnaHRsaW5lIHRvd2FyZCB0aGUgRm94IVxuICAgICAgWzE0LCAtMTAuNSwgMC4wXSwgICAgIC8vIEZyYW1pbmcgdGhlIFN1bmtlbiBSdWluIENvdXJ0eWFyZFxuICAgICAgWzAsIC0yMiwgMC4wXSwgICAgICAgIC8vIEZyYW1pbmcgdGhlIFNlYWxlZCBCcmlkZ2UgR2F0ZVxuICAgIF07XG4gICAgZm9yIChjb25zdCBbYXgsIGF6LCByb3RdIG9mIGFyY2hTcG90cykge1xuICAgICAgY29uc3QgYXJjaCA9IGFyY2hHbHRmLnNjZW5lLmNsb25lKHRydWUpO1xuICAgICAgYXJjaC5wb3NpdGlvbi5zZXQoYXgsIHRoaXMuZ2V0VGVycmFpbkhlaWdodChheCwgYXopIC0gMC4xLCBheik7XG4gICAgICBhcmNoLnJvdGF0aW9uLnkgPSByb3Q7XG4gICAgICBhcmNoLnRyYXZlcnNlKChjKSA9PiB7XG4gICAgICAgIGlmICgoYyBhcyBUSFJFRS5NZXNoKS5pc01lc2gpIHtcbiAgICAgICAgICBjLmNhc3RTaGFkb3cgPSB0cnVlO1xuICAgICAgICAgIGMucmVjZWl2ZVNoYWRvdyA9IHRydWU7XG4gICAgICAgIH1cbiAgICAgIH0pO1xuICAgICAgdGhpcy5ncm91cC5hZGQoYXJjaCk7XG4gICAgfVxuXG4gICAgLy8gMy4gUGxhY2UgdGhlIEF3YWtlbmluZyBTYW5jdHVhcnkgYXQgKC0xNiwgeSwgLTY2KVxuICAgIGNvbnN0IHN5ID0gdGhpcy5nZXRUZXJyYWluSGVpZ2h0KHRoaXMuc2FuY3R1YXJ5UG9zLngsIHRoaXMuc2FuY3R1YXJ5UG9zLnopO1xuICAgIHRoaXMuc2FuY3R1YXJ5UG9zLnkgPSBzeTtcbiAgICBjb25zdCBzYW5jID0gc2FuY3R1YXJ5R2x0Zi5zY2VuZTtcbiAgICBzYW5jLnBvc2l0aW9uLnNldCh0aGlzLnNhbmN0dWFyeVBvcy54LCBzeSAtIDAuMDUsIHRoaXMuc2FuY3R1YXJ5UG9zLnopO1xuICAgIHNhbmMudHJhdmVyc2UoKGMpID0+IHtcbiAgICAgIGlmICgoYyBhcyBUSFJFRS5NZXNoKS5pc01lc2gpIHtcbiAgICAgICAgYy5jYXN0U2hhZG93ID0gdHJ1ZTtcbiAgICAgICAgYy5yZWNlaXZlU2hhZG93ID0gdHJ1ZTtcbiAgICAgIH1cbiAgICAgIGlmIChjLm5hbWUgPT09ICdzYW5jdHVhcnlfY3J5c3RhbCcpIHtcbiAgICAgICAgdGhpcy5zYW5jdHVhcnlDcnlzdGFsID0gYztcbiAgICAgIH1cbiAgICB9KTtcbiAgICB0aGlzLmdyb3VwLmFkZChzYW5jKTtcblxuICAgIHRoaXMuYXdha2VuaW5nTGlnaHQgPSBuZXcgVEhSRUUuUG9pbnRMaWdodCgweDVlZjJkZiwgNC4wLCAyMCwgMS41KTtcbiAgICB0aGlzLmF3YWtlbmluZ0xpZ2h0LnBvc2l0aW9uLnNldCh0aGlzLnNhbmN0dWFyeVBvcy54LCBzeSArIDMuNSwgdGhpcy5zYW5jdHVhcnlQb3Mueik7XG4gICAgdGhpcy5ncm91cC5hZGQodGhpcy5hd2FrZW5pbmdMaWdodCk7XG5cbiAgICAvLyBTdXBlcm5hdHVyYWwgYXdha2VuaW5nIGxpZ2h0IGJlYW1zIChoaWRkZW4gdW50aWwgU3RhZ2UgNCBjbGltYXgpXG4gICAgY29uc3QgYmVhbUdlbyA9IG5ldyBUSFJFRS5DeWxpbmRlckdlb21ldHJ5KDAuMjgsIDAuNTUsIDI4LCAxMiwgMSwgdHJ1ZSk7XG4gICAgY29uc3QgYmVhbU1hdCA9IG5ldyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCh7XG4gICAgICBjb2xvcjogMHg3ZWZjZjAsXG4gICAgICB0cmFuc3BhcmVudDogdHJ1ZSxcbiAgICAgIG9wYWNpdHk6IDAuMCxcbiAgICAgIGJsZW5kaW5nOiBUSFJFRS5BZGRpdGl2ZUJsZW5kaW5nLFxuICAgICAgc2lkZTogVEhSRUUuRG91YmxlU2lkZSxcbiAgICAgIGRlcHRoV3JpdGU6IGZhbHNlLFxuICAgIH0pO1xuICAgIGNvbnN0IGNlbnRyYWxCZWFtID0gbmV3IFRIUkVFLk1lc2goYmVhbUdlbywgYmVhbU1hdCk7XG4gICAgY2VudHJhbEJlYW0ucG9zaXRpb24uc2V0KHRoaXMuc2FuY3R1YXJ5UG9zLngsIHN5ICsgMTQsIHRoaXMuc2FuY3R1YXJ5UG9zLnopO1xuICAgIHRoaXMuZ3JvdXAuYWRkKGNlbnRyYWxCZWFtKTtcbiAgICB0aGlzLmF3YWtlbmluZ0JlYW1zLnB1c2goY2VudHJhbEJlYW0pO1xuICB9XG5cbiAgcHVibGljIG9wZW5HYXRlKCk6IHZvaWQge1xuICAgIGlmICh0aGlzLmdhdGVPcGVuKSByZXR1cm47XG4gICAgdGhpcy5nYXRlT3BlbiA9IHRydWU7XG4gICAgdGhpcy5nYXRlQ29sbGlkZXIuYWN0aXZlID0gZmFsc2U7XG4gICAgKHRoaXMucnVuZUNyeXN0YWwubWF0ZXJpYWwgYXMgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwpLmVtaXNzaXZlLnNldEhleCgweGZmZDI2OSk7XG4gICAgdGhpcy5ydW5lTGlnaHQuY29sb3Iuc2V0SGV4KDB4ZmZkMjY5KTtcbiAgICB0aGlzLnJ1bmVMaWdodC5pbnRlbnNpdHkgPSA1LjU7XG4gIH1cblxuICBwdWJsaWMgc2hhdHRlckNyYWNrZWRXYWxsKCk6IHZvaWQge1xuICAgIGlmICh0aGlzLndhbGxTaGF0dGVyZWQpIHJldHVybjtcbiAgICB0aGlzLndhbGxTaGF0dGVyZWQgPSB0cnVlO1xuICAgIHRoaXMuY3JhY2tlZFdhbGxDb2xsaWRlci5hY3RpdmUgPSBmYWxzZTtcbiAgICB0aGlzLmNyYWNrZWRXYWxsR3JvdXAudmlzaWJsZSA9IGZhbHNlO1xuXG4gICAgLy8gU3Bhd24gMjAgdHVtYmxpbmcgM0Qgc3RvbmUgZGVicmlzIGNodW5rcyFcbiAgICBjb25zdCBjaHVua01hdCA9IG5ldyBUSFJFRS5NZXNoU3RhbmRhcmRNYXRlcmlhbCh7XG4gICAgICBtYXA6IHRoaXMuc3RvbmVUZXgsXG4gICAgICBjb2xvcjogMHg5YjkyODIsXG4gICAgICByb3VnaG5lc3M6IDAuOSxcbiAgICB9KTtcbiAgICBjb25zdCBiYXNlWSA9IHRoaXMuY3JhY2tlZFdhbGxQb3MueTtcbiAgICBmb3IgKGxldCBpID0gMDsgaSA8IDIwOyBpKyspIHtcbiAgICAgIGNvbnN0IHNpemUgPSAwLjQ1ICsgTWF0aC5yYW5kb20oKSAqIDAuNjU7XG4gICAgICBjb25zdCBtZXNoID0gbmV3IFRIUkVFLk1lc2gobmV3IFRIUkVFLkRvZGVjYWhlZHJvbkdlb21ldHJ5KHNpemUsIDApLCBjaHVua01hdCk7XG4gICAgICBtZXNoLnBvc2l0aW9uLnNldChcbiAgICAgICAgdGhpcy5jcmFja2VkV2FsbFBvcy54ICsgKE1hdGgucmFuZG9tKCkgLSAwLjUpICogNi41LFxuICAgICAgICBiYXNlWSArIDAuNiArIE1hdGgucmFuZG9tKCkgKiAzLjgsXG4gICAgICAgIHRoaXMuY3JhY2tlZFdhbGxQb3MueiArIChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDEuNFxuICAgICAgKTtcbiAgICAgIG1lc2guY2FzdFNoYWRvdyA9IHRydWU7XG4gICAgICBtZXNoLnJlY2VpdmVTaGFkb3cgPSB0cnVlO1xuICAgICAgdGhpcy5ncm91cC5hZGQobWVzaCk7XG4gICAgICB0aGlzLmRlYnJpc0NodW5rcy5wdXNoKHtcbiAgICAgICAgbWVzaCxcbiAgICAgICAgdmVsOiBuZXcgVEhSRUUuVmVjdG9yMyhcbiAgICAgICAgICAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiA5LjUsXG4gICAgICAgICAgMy41ICsgTWF0aC5yYW5kb20oKSAqIDYuNSxcbiAgICAgICAgICAtNC41IC0gTWF0aC5yYW5kb20oKSAqIDguMFxuICAgICAgICApLFxuICAgICAgICByb3RWZWw6IG5ldyBUSFJFRS5WZWN0b3IzKFxuICAgICAgICAgIChNYXRoLnJhbmRvbSgpIC0gMC41KSAqIDcsXG4gICAgICAgICAgKE1hdGgucmFuZG9tKCkgLSAwLjUpICogNyxcbiAgICAgICAgICAoTWF0aC5yYW5kb20oKSAtIDAuNSkgKiA3XG4gICAgICAgICksXG4gICAgICAgIHNldHRsZWQ6IGZhbHNlLFxuICAgICAgfSk7XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHRyaWdnZXJTaG9ja3dhdmUocG9zOiBUSFJFRS5WZWN0b3IzKTogdm9pZCB7XG4gICAgdGhpcy5zaG9ja3dhdmVSaW5nLnBvc2l0aW9uLnNldChwb3MueCwgdGhpcy5nZXRUZXJyYWluSGVpZ2h0KHBvcy54LCBwb3MueikgKyAwLjE4LCBwb3Mueik7XG4gICAgdGhpcy5zaG9ja3dhdmVSaW5nLnNjYWxlLnNldFNjYWxhcigwLjUpO1xuICAgIHRoaXMuc2hvY2t3YXZlUmluZy52aXNpYmxlID0gdHJ1ZTtcbiAgICB0aGlzLnNob2Nrd2F2ZVRpbWVyID0gMC43NTtcbiAgfVxuXG4gIHB1YmxpYyByZXNldFdvcmxkU3RhdGUoZ2F0ZU9wZW46IGJvb2xlYW4sIHdhbGxTaGF0dGVyZWQ6IGJvb2xlYW4pOiB2b2lkIHtcbiAgICB0aGlzLmdhdGVPcGVuID0gZ2F0ZU9wZW47XG4gICAgdGhpcy5nYXRlT3BlblByb2dyZXNzID0gZ2F0ZU9wZW4gPyAxIDogMDtcbiAgICB0aGlzLmdhdGVDb2xsaWRlci5hY3RpdmUgPSAhZ2F0ZU9wZW47XG4gICAgdGhpcy5nYXRlTWVzaC5wb3NpdGlvbi55ID0gZ2F0ZU9wZW4gPyA3LjMgOiAyLjU7XG4gICAgKHRoaXMucnVuZUNyeXN0YWwubWF0ZXJpYWwgYXMgVEhSRUUuTWVzaFN0YW5kYXJkTWF0ZXJpYWwpLmVtaXNzaXZlLnNldEhleChnYXRlT3BlbiA/IDB4ZmZkMjY5IDogMHgzNWUwY2MpO1xuICAgIHRoaXMucnVuZUxpZ2h0LmNvbG9yLnNldEhleChnYXRlT3BlbiA/IDB4ZmZkMjY5IDogMHg1ZWYyZGYpO1xuXG4gICAgLy8gQ2xlYXIgb2xkIGRlYnJpc1xuICAgIGZvciAoY29uc3QgZCBvZiB0aGlzLmRlYnJpc0NodW5rcykge1xuICAgICAgdGhpcy5ncm91cC5yZW1vdmUoZC5tZXNoKTtcbiAgICAgIGQubWVzaC5nZW9tZXRyeS5kaXNwb3NlKCk7XG4gICAgfVxuICAgIHRoaXMuZGVicmlzQ2h1bmtzID0gW107XG5cbiAgICB0aGlzLndhbGxTaGF0dGVyZWQgPSB3YWxsU2hhdHRlcmVkO1xuICAgIHRoaXMuY3JhY2tlZFdhbGxDb2xsaWRlci5hY3RpdmUgPSAhd2FsbFNoYXR0ZXJlZDtcbiAgICB0aGlzLmNyYWNrZWRXYWxsR3JvdXAudmlzaWJsZSA9ICF3YWxsU2hhdHRlcmVkO1xuXG4gICAgdGhpcy5ib3VsZGVyUG9zLnNldCgtNi41LCB0aGlzLmdldFRlcnJhaW5IZWlnaHQoLTYuNSwgLTQ0KSArIDEuMDUsIC00NCk7XG4gICAgdGhpcy5ib3VsZGVyTWVzaC5wb3NpdGlvbi5jb3B5KHRoaXMuYm91bGRlclBvcyk7XG4gICAgdGhpcy5wbGF0ZUFjdGl2YXRlZCA9IGZhbHNlO1xuICAgIHRoaXMuYXdha2VuaW5nUHJvZ3Jlc3MgPSAwO1xuICAgIGZvciAoY29uc3QgYiBvZiB0aGlzLmF3YWtlbmluZ0JlYW1zKSB7XG4gICAgICAoYi5tYXRlcmlhbCBhcyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCkub3BhY2l0eSA9IDA7XG4gICAgfVxuICB9XG5cbiAgLyoqXG4gICAqIFJlc29sdmVzIGhvcml6b250YWwgY29sbGlzaW9ucyBhZ2FpbnN0IGFjdGl2ZSBib3ggY29sbGlkZXJzLCB0cmVlcywgdmFsbGV5IGJvdW5kcywgYW5kIHB1c2hhYmxlIGJvdWxkZXIuXG4gICAqL1xuICBwdWJsaWMgcmVzb2x2ZUNvbGxpc2lvbihcbiAgICBwb3M6IFRIUkVFLlZlY3RvcjMsXG4gICAgcmFkaXVzOiBudW1iZXIsXG4gICAgaGVpZ2h0OiBudW1iZXIsXG4gICAgX2NhbkZsb2F0OiBib29sZWFuLFxuICAgIGlzRWNobzogYm9vbGVhbixcbiAgICBpc1N0b25lYmFjayA9IGZhbHNlXG4gICk6IHZvaWQge1xuICAgIC8vIDEuIEtlZXAgaW5zaWRlIHBsYXlhYmxlIHZhbGxleSByaW1cbiAgICBjb25zdCBjeCA9IHBvcy54O1xuICAgIGNvbnN0IGN6ID0gcG9zLnogKyAxMjtcbiAgICBjb25zdCBtYXhSID0gNjQ7XG4gICAgY29uc3QgZCA9IE1hdGguaHlwb3QoY3gsIGN6ICogMC44Mik7XG4gICAgaWYgKGQgPiBtYXhSKSB7XG4gICAgICBjb25zdCBzID0gbWF4UiAvIGQ7XG4gICAgICBwb3MueCA9IGN4ICogcztcbiAgICAgIHBvcy56ID0gY3ogKiBzIC0gMTI7XG4gICAgfVxuXG4gICAgLy8gMi4gQm94IGNvbGxpZGVycyAocmlkZ2VzLCB0dW5uZWwgY2VpbGluZywgc2VhbGVkIGdhdGUsIGNyYWNrZWQgd2FsbClcbiAgICBmb3IgKGNvbnN0IGJveCBvZiB0aGlzLmJveENvbGxpZGVycykge1xuICAgICAgaWYgKCFib3guYWN0aXZlKSBjb250aW51ZTtcbiAgICAgIC8vIExvdy1jZWlsaW5nIHR1bm5lbCBjaGVjazogc2hvcnQgYm9kaWVzIChGb3gpIHBhc3MgcmlnaHQgdW5kZXIhXG4gICAgICBpZiAoYm94LmNlaWxpbmdIZWlnaHQgIT09IHVuZGVmaW5lZCkge1xuICAgICAgICBpZiAoIWlzRWNobyAmJiBoZWlnaHQgPD0gYm94LmNlaWxpbmdIZWlnaHQpIHtcbiAgICAgICAgICBjb250aW51ZTtcbiAgICAgICAgfVxuICAgICAgfVxuXG4gICAgICBjb25zdCBjbG9zZXN0WCA9IE1hdGgubWF4KGJveC5taW5YLCBNYXRoLm1pbihwb3MueCwgYm94Lm1heFgpKTtcbiAgICAgIGNvbnN0IGNsb3Nlc3RaID0gTWF0aC5tYXgoYm94Lm1pblosIE1hdGgubWluKHBvcy56LCBib3gubWF4WikpO1xuICAgICAgY29uc3QgZHggPSBwb3MueCAtIGNsb3Nlc3RYO1xuICAgICAgY29uc3QgZHogPSBwb3MueiAtIGNsb3Nlc3RaO1xuICAgICAgY29uc3QgZGlzdFNxID0gZHggKiBkeCArIGR6ICogZHo7XG4gICAgICBpZiAoZGlzdFNxIDwgcmFkaXVzICogcmFkaXVzKSB7XG4gICAgICAgIGlmIChkaXN0U3EgPiAxZS02KSB7XG4gICAgICAgICAgY29uc3QgZGlzdCA9IE1hdGguc3FydChkaXN0U3EpO1xuICAgICAgICAgIGNvbnN0IHB1c2ggPSByYWRpdXMgLSBkaXN0O1xuICAgICAgICAgIHBvcy54ICs9IChkeCAvIGRpc3QpICogcHVzaDtcbiAgICAgICAgICBwb3MueiArPSAoZHogLyBkaXN0KSAqIHB1c2g7XG4gICAgICAgIH0gZWxzZSB7XG4gICAgICAgICAgLy8gSW5zaWRlIGJveDogcHVzaCBvdXQgYWxvbmcgbmVhcmVzdCBheGlzXG4gICAgICAgICAgY29uc3QgZGwgPSBNYXRoLmFicyhwb3MueCAtIGJveC5taW5YKTtcbiAgICAgICAgICBjb25zdCBkciA9IE1hdGguYWJzKGJveC5tYXhYIC0gcG9zLngpO1xuICAgICAgICAgIGNvbnN0IGRiID0gTWF0aC5hYnMocG9zLnogLSBib3gubWluWik7XG4gICAgICAgICAgY29uc3QgZGYgPSBNYXRoLmFicyhib3gubWF4WiAtIHBvcy56KTtcbiAgICAgICAgICBjb25zdCBtID0gTWF0aC5taW4oZGwsIGRyLCBkYiwgZGYpO1xuICAgICAgICAgIGlmIChtID09PSBkbCkgcG9zLnggPSBib3gubWluWCAtIHJhZGl1cztcbiAgICAgICAgICBlbHNlIGlmIChtID09PSBkcikgcG9zLnggPSBib3gubWF4WCArIHJhZGl1cztcbiAgICAgICAgICBlbHNlIGlmIChtID09PSBkYikgcG9zLnogPSBib3gubWluWiAtIHJhZGl1cztcbiAgICAgICAgICBlbHNlIHBvcy56ID0gYm94Lm1heFogKyByYWRpdXM7XG4gICAgICAgIH1cbiAgICAgIH1cbiAgICB9XG5cbiAgICAvLyAzLiBUcmVlIHRydW5rcyAmIHBlZGVzdGFsc1xuICAgIGZvciAoY29uc3QgY3lsIG9mIHRoaXMuY3lsQ29sbGlkZXJzKSB7XG4gICAgICBjb25zdCBkeCA9IHBvcy54IC0gY3lsLng7XG4gICAgICBjb25zdCBkeiA9IHBvcy56IC0gY3lsLno7XG4gICAgICBjb25zdCBtaW5EID0gcmFkaXVzICsgY3lsLnJhZGl1cztcbiAgICAgIGNvbnN0IGRpc3RTcSA9IGR4ICogZHggKyBkeiAqIGR6O1xuICAgICAgaWYgKGRpc3RTcSA8IG1pbkQgKiBtaW5EICYmIGRpc3RTcSA+IDFlLTYpIHtcbiAgICAgICAgY29uc3QgZGlzdCA9IE1hdGguc3FydChkaXN0U3EpO1xuICAgICAgICBjb25zdCBwdXNoID0gbWluRCAtIGRpc3Q7XG4gICAgICAgIHBvcy54ICs9IChkeCAvIGRpc3QpICogcHVzaDtcbiAgICAgICAgcG9zLnogKz0gKGR6IC8gZGlzdCkgKiBwdXNoO1xuICAgICAgfVxuICAgIH1cblxuICAgIC8vIDQuIFB1c2hhYmxlIGJvdWxkZXIgaW4gQmFzYWx0IEdvcmdlIChTdG9uZWJhY2sgY2FuIHNob3ZlIGl0IG9udG8gdGhlIHByZXNzdXJlIHBsYXRlISlcbiAgICBjb25zdCBiZHggPSBwb3MueCAtIHRoaXMuYm91bGRlclBvcy54O1xuICAgIGNvbnN0IGJkeiA9IHBvcy56IC0gdGhpcy5ib3VsZGVyUG9zLno7XG4gICAgY29uc3QgYk1pbiA9IHJhZGl1cyArIDEuMTtcbiAgICBjb25zdCBiRGlzdFNxID0gYmR4ICogYmR4ICsgYmR6ICogYmR6O1xuICAgIGlmIChiRGlzdFNxIDwgYk1pbiAqIGJNaW4gJiYgYkRpc3RTcSA+IDFlLTYpIHtcbiAgICAgIGNvbnN0IGRpc3QgPSBNYXRoLnNxcnQoYkRpc3RTcSk7XG4gICAgICBjb25zdCBvdmVybGFwID0gYk1pbiAtIGRpc3Q7XG4gICAgICBjb25zdCBueCA9IGJkeCAvIGRpc3Q7XG4gICAgICBjb25zdCBueiA9IGJkeiAvIGRpc3Q7XG4gICAgICBpZiAoaXNTdG9uZWJhY2spIHtcbiAgICAgICAgdGhpcy5ib3VsZGVyUG9zLnggLT0gbnggKiBvdmVybGFwICogMC42NTtcbiAgICAgICAgdGhpcy5ib3VsZGVyUG9zLnogLT0gbnogKiBvdmVybGFwICogMC42NTtcbiAgICAgICAgdGhpcy5ib3VsZGVyUG9zLnkgPSB0aGlzLmdldFRlcnJhaW5IZWlnaHQodGhpcy5ib3VsZGVyUG9zLngsIHRoaXMuYm91bGRlclBvcy56KSArIDEuMDU7XG4gICAgICAgIHRoaXMuYm91bGRlck1lc2gucG9zaXRpb24uY29weSh0aGlzLmJvdWxkZXJQb3MpO1xuICAgICAgICB0aGlzLmJvdWxkZXJNZXNoLnJvdGF0aW9uLnogKz0gbnggKiBvdmVybGFwICogMC41O1xuICAgICAgICB0aGlzLmJvdWxkZXJNZXNoLnJvdGF0aW9uLnggLT0gbnogKiBvdmVybGFwICogMC41O1xuICAgICAgICBwb3MueCArPSBueCAqIG92ZXJsYXAgKiAwLjM1O1xuICAgICAgICBwb3MueiArPSBueiAqIG92ZXJsYXAgKiAwLjM1O1xuICAgICAgfSBlbHNlIHtcbiAgICAgICAgcG9zLnggKz0gbnggKiBvdmVybGFwO1xuICAgICAgICBwb3MueiArPSBueiAqIG92ZXJsYXA7XG4gICAgICB9XG4gICAgfVxuICB9XG5cbiAgcHVibGljIHVwZGF0ZShkdDogbnVtYmVyLCBzY2VudEFjdGl2ZTogYm9vbGVhbik6IHZvaWQge1xuICAgIHRoaXMudGltZSArPSBkdDtcblxuICAgIC8vIEFuaW1hdGUgc2VhbGVkIGdhdGUgc2xpZGluZyBvcGVuXG4gICAgaWYgKHRoaXMuZ2F0ZU9wZW4gJiYgdGhpcy5nYXRlT3BlblByb2dyZXNzIDwgMSkge1xuICAgICAgdGhpcy5nYXRlT3BlblByb2dyZXNzID0gTWF0aC5taW4oMSwgdGhpcy5nYXRlT3BlblByb2dyZXNzICsgZHQgKiAwLjU1KTtcbiAgICAgIGNvbnN0IGVhc2UgPSAxIC0gTWF0aC5wb3coMSAtIHRoaXMuZ2F0ZU9wZW5Qcm9ncmVzcywgMyk7XG4gICAgICB0aGlzLmdhdGVNZXNoLnBvc2l0aW9uLnkgPSAyLjUgKyBlYXNlICogNC44O1xuICAgIH1cblxuICAgIC8vIFNwaW4gJiBmbG9hdCBydW5lIGNyeXN0YWxcbiAgICBpZiAodGhpcy5ydW5lQ3J5c3RhbCkge1xuICAgICAgdGhpcy5ydW5lQ3J5c3RhbC5yb3RhdGlvbi55ICs9IGR0ICogMS42O1xuICAgICAgdGhpcy5ydW5lQ3J5c3RhbC5wb3NpdGlvbi55ID0gdGhpcy5ydW5lUGVkZXN0YWxQb3MueSArIDEuODUgKyBNYXRoLnNpbih0aGlzLnRpbWUgKiAyLjgpICogMC4xMjtcbiAgICB9XG5cbiAgICAvLyBTcGluICYgZmxvYXQgc2FuY3R1YXJ5IGNyeXN0YWxcbiAgICBpZiAodGhpcy5zYW5jdHVhcnlDcnlzdGFsKSB7XG4gICAgICB0aGlzLnNhbmN0dWFyeUNyeXN0YWwucm90YXRpb24ueSArPSBkdCAqICgxLjIgKyB0aGlzLmF3YWtlbmluZ1Byb2dyZXNzICogNC4wKTtcbiAgICAgIHRoaXMuc2FuY3R1YXJ5Q3J5c3RhbC5wb3NpdGlvbi55ID0gMy4yICsgTWF0aC5zaW4odGhpcy50aW1lICogMi4yKSAqIDAuMTggKyB0aGlzLmF3YWtlbmluZ1Byb2dyZXNzICogMS40O1xuICAgIH1cblxuICAgIC8vIEF3YWtlbmluZyBiZWFtcyAmIGxpZ2h0IHN3ZWxsXG4gICAgaWYgKHRoaXMuYXdha2VuaW5nUHJvZ3Jlc3MgPiAwKSB7XG4gICAgICBmb3IgKGNvbnN0IGIgb2YgdGhpcy5hd2FrZW5pbmdCZWFtcykge1xuICAgICAgICAoYi5tYXRlcmlhbCBhcyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCkub3BhY2l0eSA9IE1hdGgubWluKDAuNjIsIHRoaXMuYXdha2VuaW5nUHJvZ3Jlc3MgKiAwLjc1KTtcbiAgICAgICAgYi5zY2FsZS5zZXQoMSArIHRoaXMuYXdha2VuaW5nUHJvZ3Jlc3MgKiAxLjgsIDEsIDEgKyB0aGlzLmF3YWtlbmluZ1Byb2dyZXNzICogMS44KTtcbiAgICAgIH1cbiAgICAgIHRoaXMuYXdha2VuaW5nTGlnaHQuaW50ZW5zaXR5ID0gNC4wICsgdGhpcy5hd2FrZW5pbmdQcm9ncmVzcyAqIDE0LjA7XG4gICAgfVxuXG4gICAgLy8gQ2hlY2sgaGVhdnkgcHJlc3N1cmUgcGxhdGUgYWN0aXZhdGlvbiAoZWl0aGVyIFN0b25lYmFjayBvciBCb3VsZGVyIG9uIGl0KVxuICAgIGNvbnN0IGJvdWxkZXJPblBsYXRlID0gTWF0aC5oeXBvdChcbiAgICAgIHRoaXMuYm91bGRlclBvcy54IC0gdGhpcy5wcmVzc3VyZVBsYXRlUG9zLngsXG4gICAgICB0aGlzLmJvdWxkZXJQb3MueiAtIHRoaXMucHJlc3N1cmVQbGF0ZVBvcy56XG4gICAgKSA8IDEuODtcbiAgICBpZiAoYm91bGRlck9uUGxhdGUgJiYgIXRoaXMucGxhdGVBY3RpdmF0ZWQpIHtcbiAgICAgIHRoaXMucGxhdGVBY3RpdmF0ZWQgPSB0cnVlO1xuICAgICAgKHRoaXMucGxhdGVNZXNoLm1hdGVyaWFsIGFzIFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKS5lbWlzc2l2ZS5zZXRIZXgoMHg1ZWYyZGYpO1xuICAgICAgKHRoaXMucGxhdGVNZXNoLm1hdGVyaWFsIGFzIFRIUkVFLk1lc2hTdGFuZGFyZE1hdGVyaWFsKS5lbWlzc2l2ZUludGVuc2l0eSA9IDEuNjtcbiAgICB9XG5cbiAgICAvLyBVcGRhdGUgdHVtYmxpbmcgY3JhY2tlZC13YWxsIHN0b25lIGRlYnJpc1xuICAgIGZvciAoY29uc3QgZCBvZiB0aGlzLmRlYnJpc0NodW5rcykge1xuICAgICAgaWYgKGQuc2V0dGxlZCkgY29udGludWU7XG4gICAgICBkLnZlbC55IC09IDIwICogZHQ7XG4gICAgICBkLm1lc2gucG9zaXRpb24uYWRkU2NhbGVkVmVjdG9yKGQudmVsLCBkdCk7XG4gICAgICBkLm1lc2gucm90YXRpb24ueCArPSBkLnJvdFZlbC54ICogZHQ7XG4gICAgICBkLm1lc2gucm90YXRpb24ueSArPSBkLnJvdFZlbC55ICogZHQ7XG4gICAgICBkLm1lc2gucm90YXRpb24ueiArPSBkLnJvdFZlbC56ICogZHQ7XG4gICAgICBjb25zdCBncm91bmQgPSB0aGlzLmdldFRlcnJhaW5IZWlnaHQoZC5tZXNoLnBvc2l0aW9uLngsIGQubWVzaC5wb3NpdGlvbi56KSArIDAuMzU7XG4gICAgICBpZiAoZC5tZXNoLnBvc2l0aW9uLnkgPD0gZ3JvdW5kKSB7XG4gICAgICAgIGQubWVzaC5wb3NpdGlvbi55ID0gZ3JvdW5kO1xuICAgICAgICBkLnZlbC55ICo9IC0wLjMyO1xuICAgICAgICBkLnZlbC54ICo9IDAuNjU7XG4gICAgICAgIGQudmVsLnogKj0gMC42NTtcbiAgICAgICAgZC5yb3RWZWwubXVsdGlwbHlTY2FsYXIoMC42KTtcbiAgICAgICAgaWYgKE1hdGguYWJzKGQudmVsLnkpIDwgMC41ICYmIGQudmVsLmxlbmd0aFNxKCkgPCAwLjM1KSB7XG4gICAgICAgICAgZC5zZXR0bGVkID0gdHJ1ZTtcbiAgICAgICAgfVxuICAgICAgfVxuICAgIH1cblxuICAgIC8vIFVwZGF0ZSBTY2VudCBWaXNpb24gdHJhaWwgZ2xvd1xuICAgIGNvbnN0IHRhcmdldFNjZW50ID0gc2NlbnRBY3RpdmUgPyAxLjAgOiAwLjA7XG4gICAgdGhpcy5zY2VudEludGVuc2l0eSArPSAodGFyZ2V0U2NlbnQgLSB0aGlzLnNjZW50SW50ZW5zaXR5KSAqIE1hdGgubWluKDEsIGR0ICogNik7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCB0aGlzLnNjZW50Tm9kZXMubGVuZ3RoOyBpKyspIHtcbiAgICAgIGNvbnN0IG5vZGUgPSB0aGlzLnNjZW50Tm9kZXNbaV07XG4gICAgICBjb25zdCBtYXQgPSBub2RlLm1hdGVyaWFsIGFzIFRIUkVFLk1lc2hCYXNpY01hdGVyaWFsO1xuICAgICAgaWYgKHRoaXMuc2NlbnRJbnRlbnNpdHkgPiAwLjAyKSB7XG4gICAgICAgIG5vZGUudmlzaWJsZSA9IHRydWU7XG4gICAgICAgIGNvbnN0IHdhdmUgPSAwLjY1ICsgMC4zNSAqIE1hdGguc2luKHRoaXMudGltZSAqIDUuMCAtIGkgKiAwLjYpO1xuICAgICAgICBtYXQub3BhY2l0eSA9IHRoaXMuc2NlbnRJbnRlbnNpdHkgKiAwLjg1ICogd2F2ZTtcbiAgICAgICAgbm9kZS5zY2FsZS5zZXRTY2FsYXIoMC44NSArIDAuMzUgKiB3YXZlKTtcbiAgICAgIH0gZWxzZSB7XG4gICAgICAgIG5vZGUudmlzaWJsZSA9IGZhbHNlO1xuICAgICAgfVxuICAgIH1cblxuICAgIC8vIFNob2Nrd2F2ZSByaW5nIGFuaW1hdGlvblxuICAgIGlmICh0aGlzLnNob2Nrd2F2ZVRpbWVyID4gMCkge1xuICAgICAgdGhpcy5zaG9ja3dhdmVUaW1lciA9IE1hdGgubWF4KDAsIHRoaXMuc2hvY2t3YXZlVGltZXIgLSBkdCk7XG4gICAgICBjb25zdCBwID0gMS4wIC0gdGhpcy5zaG9ja3dhdmVUaW1lciAvIDAuNzU7XG4gICAgICB0aGlzLnNob2Nrd2F2ZVJpbmcuc2NhbGUuc2V0U2NhbGFyKDAuOCArIHAgKiA4LjUpO1xuICAgICAgKHRoaXMuc2hvY2t3YXZlUmluZy5tYXRlcmlhbCBhcyBUSFJFRS5NZXNoQmFzaWNNYXRlcmlhbCkub3BhY2l0eSA9ICgxIC0gcCkgKiAwLjg1O1xuICAgICAgaWYgKHRoaXMuc2hvY2t3YXZlVGltZXIgPD0gMCkgdGhpcy5zaG9ja3dhdmVSaW5nLnZpc2libGUgPSBmYWxzZTtcbiAgICB9XG5cbiAgICAvLyBBbmltYXRlIHdhdGVyZmFsbCBtaXN0IGZhbGxpbmdcbiAgICBjb25zdCB3UG9zID0gdGhpcy53YXRlcmZhbGxQYXJ0aWNsZXMuZ2VvbWV0cnkuYXR0cmlidXRlcy5wb3NpdGlvbiBhcyBUSFJFRS5CdWZmZXJBdHRyaWJ1dGU7XG4gICAgZm9yIChsZXQgaSA9IDA7IGkgPCB3UG9zLmNvdW50OyBpKyspIHtcbiAgICAgIGxldCB5ID0gd1Bvcy5nZXRZKGkpIC0gZHQgKiA2LjU7XG4gICAgICBpZiAoeSA8IC0wLjIpIHkgPSAxMC44O1xuICAgICAgd1Bvcy5zZXRZKGksIHkpO1xuICAgIH1cbiAgICB3UG9zLm5lZWRzVXBkYXRlID0gdHJ1ZTtcblxuICAgIC8vIEdlbnRsZSBmbG9hdGluZyBmb3Jlc3QgcG9sbGVuIG1vdGVzXG4gICAgdGhpcy5mb3Jlc3RNb3Rlcy5wb3NpdGlvbi55ID0gTWF0aC5zaW4odGhpcy50aW1lICogMC42KSAqIDAuNDU7XG5cbiAgICAvLyBTdWJ0bGUgcml2ZXIgc2hpbW1lclxuICAgIHRoaXMud2F0ZXJNZXNoLnBvc2l0aW9uLnkgPSAtMC40MiArIE1hdGguc2luKHRoaXMudGltZSAqIDEuNCkgKiAwLjA0O1xuICB9XG59XG4iLCAiaW1wb3J0IHsgVmVzc2VsR2FtZSB9IGZyb20gJy4vZ2FtZSc7XG5cbmNvbnN0IGNhbnZhcyA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKCdnYW1lLWNhbnZhcycpIGFzIEhUTUxDYW52YXNFbGVtZW50IHwgbnVsbDtcbmlmICghY2FudmFzKSB7XG4gIHRocm93IG5ldyBFcnJvcignTWlzc2luZyAjZ2FtZS1jYW52YXMgZWxlbWVudCcpO1xufVxuXG5jb25zdCBnYW1lID0gbmV3IFZlc3NlbEdhbWUoY2FudmFzKTtcblxuY29uc3Qgb25SZXNpemUgPSAoKSA9PiBnYW1lLmhhbmRsZVJlc2l6ZSgpO1xud2luZG93LmFkZEV2ZW50TGlzdGVuZXIoJ3Jlc2l6ZScsIG9uUmVzaXplKTtcblxuY2FudmFzLmFkZEV2ZW50TGlzdGVuZXIoJ3dlYmdsY29udGV4dGxvc3QnLCAoZSkgPT4ge1xuICBlLnByZXZlbnREZWZhdWx0KCk7XG59KTtcblxuZ2FtZS5zdGFydExvb3AoKTtcbiJdLAogICJtYXBwaW5ncyI6ICI7QUFBQSxZQUFZQSxZQUFXO0FBQ3ZCLFNBQVMsa0JBQWtCOzs7QUNBM0IsU0FBUyxRQUFBQyxhQUFZOzs7QUNPZCxJQUFNLFNBQVM7QUFTZixJQUFNLFVBQVU7QUFXaEIsSUFBTSxNQUFNO0FBb0JaLElBQU0sWUFBWTtBQWFsQixJQUFNLDJCQUEyQjtBQUNqQyxJQUFNLGlCQUFpQjtBQUl2QixJQUFNLGlCQUFpQixJQUFJLElBQUksSUFBSTtBQUNuQyxJQUFNLGtCQUFrQixpQkFBaUI7QUFDekMsSUFBTSxtQkFBbUI7QUFHekIsSUFBTSxtQkFBbUIsb0JBQW9CO0FBSTdDLElBQU0sa0JBQWtCLEtBQUssSUFBSyxHQUFHLEdBQUs7QUFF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LFVBQVUsNkJBQTZCO0FBQUEsSUFDaEQsQ0FBQztBQUdELFVBQU0sZUFBZSxTQUFTO0FBQzlCLFVBQU0sZ0JBQWlEO0FBQUE7QUFBQSxNQUVyRCxDQUFDLElBQUksSUFBSSxHQUFHO0FBQUEsTUFBRyxDQUFDLElBQUksSUFBSSxHQUFHO0FBQUEsTUFBRyxDQUFDLEtBQUssSUFBSSxJQUFJO0FBQUEsTUFBRyxDQUFDLElBQUksSUFBSSxJQUFJO0FBQUEsTUFDNUQsQ0FBQyxJQUFJLElBQUksSUFBSTtBQUFBLE1BQUcsQ0FBQyxJQUFJLElBQUksSUFBSTtBQUFBLE1BQUcsQ0FBQyxLQUFLLElBQUksR0FBRztBQUFBLE1BQUcsQ0FBQyxJQUFJLElBQUksR0FBRztBQUFBLE1BQzVELENBQUMsS0FBSyxJQUFJLElBQUk7QUFBQSxNQUFHLENBQUMsR0FBRyxJQUFJLElBQUk7QUFBQSxNQUFHLENBQUMsSUFBSSxJQUFJLEdBQUc7QUFBQSxNQUFHLENBQUMsS0FBSyxJQUFJLEdBQUc7QUFBQTtBQUFBLE1BRTVELENBQUMsSUFBSSxJQUFJLElBQUk7QUFBQSxNQUFHLENBQUMsSUFBSSxLQUFLLElBQUk7QUFBQSxNQUFHLENBQUMsSUFBSSxLQUFLLENBQUc7QUFBQSxNQUFHLENBQUMsR0FBRyxJQUFJLEdBQUc7QUFBQSxNQUM1RCxDQUFDLElBQUksSUFBSSxHQUFHO0FBQUEsTUFBRyxDQUFDLEtBQUssS0FBSyxHQUFHO0FBQUE7QUFBQSxNQUU3QixDQUFDLElBQUksS0FBSyxHQUFHO0FBQUEsTUFBRyxDQUFDLEdBQUcsS0FBSyxHQUFHO0FBQUEsTUFBRyxDQUFDLEdBQUcsS0FBSyxJQUFJO0FBQUEsTUFBRyxDQUFDLEtBQUssS0FBSyxJQUFJO0FBQUEsTUFDOUQsQ0FBQyxLQUFLLEtBQUssR0FBRztBQUFBLE1BQUcsQ0FBQyxLQUFLLEtBQUssR0FBRztBQUFBO0FBQUEsTUFFL0IsQ0FBQyxLQUFLLEtBQUssR0FBRztBQUFBLE1BQUcsQ0FBQyxLQUFLLEtBQUssR0FBRztBQUFBLE1BQUcsQ0FBQyxJQUFJLEtBQUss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QjtBQUFBLEVBRU8sVUFBZ0I7QUFDckIseUJBQXFCLEtBQUssS0FBSztBQUMvQixTQUFLLG9CQUFvQjtBQUFBLEVBQzNCO0FBQ0Y7OztBOENsMUNBLElBQU0sU0FBUyxTQUFTLGVBQWUsYUFBYTtBQUNwRCxJQUFJLENBQUMsUUFBUTtBQUNYLFFBQU0sSUFBSSxNQUFNLDhCQUE4QjtBQUNoRDtBQUVBLElBQU0sT0FBTyxJQUFJLFdBQVcsTUFBTTtBQUVsQyxJQUFNLFdBQVcsTUFBTSxLQUFLLGFBQWE7QUFDekMsT0FBTyxpQkFBaUIsVUFBVSxRQUFRO0FBRTFDLE9BQU8saUJBQWlCLG9CQUFvQixDQUFDLE1BQU07QUFDakQsSUFBRSxlQUFlO0FBQ25CLENBQUM7QUFFRCxLQUFLLFVBQVU7IiwKICAibmFtZXMiOiBbIlRIUkVFIiwgIkJveDMiLCAib2Zmc2V0IiwgImNvdW50IiwgIm5vZGVJbmRleDMyIiwgInVpbnQxNkFycmF5IiwgInVpbnQzMkFycmF5IiwgIm5vZGVJbmRleDE2IiwgInRlbXAiLCAiQm94MyIsICJCb3gzIiwgIkJveDMiLCAiQm94MyIsICJCb3gzIiwgIkJ1ZmZlckF0dHJpYnV0ZSIsICJWZWN0b3IzIiwgIk1hdHJpeDQiLCAiVmVjdG9yMyIsICJNYXRyaXg0IiwgIkxpbmUzIiwgIlZlY3RvcjMiLCAiVmVjdG9yMiIsICJMaW5lMyIsICJQbGFuZSIsICJWZWN0b3IzIiwgImNsb3Nlc3RQb2ludExpbmVUb0xpbmUiLCAidGVtcDEiLCAidGVtcDIiLCAiY2xvc2VzdFBvaW50c1NlZ21lbnRUb1NlZ21lbnQiLCAic3BoZXJlSW50ZXJzZWN0VHJpYW5nbGUiLCAidHJpYW5nbGUiLCAiVmVjdG9yMyIsICJQbGFuZSIsICJMaW5lMyIsICJWZWN0b3IyIiwgInRyaWFuZ2xlIiwgIlZlY3RvcjMiLCAiTWF0cml4NCIsICJ0cmlhbmdsZSIsICJjbG9zZXN0UG9pbnRUb1BvaW50IiwgIkxpbmUzIiwgIlZlY3RvcjMiLCAiVmVjdG9yMyIsICJWZWN0b3IyIiwgIlRyaWFuZ2xlIiwgIlZlY3RvcjIiLCAiVmVjdG9yMyIsICJUcmlhbmdsZSIsICJ0cmlhbmdsZSIsICJfdHJhdmVyc2UiLCAiYnl0ZU9mZnNldCIsICJ0cmlhbmdsZSIsICJCb3gzIiwgIk1hdHJpeDQiLCAiQm94MyIsICJNYXRyaXg0IiwgIk1hdHJpeDQiLCAiVmVjdG9yMyIsICJNYXRyaXg0IiwgIm9iYiIsICJvYmIyIiwgInRlbXAxIiwgIlZlY3RvcjMiLCAidHJpYW5nbGUiLCAidHJpYW5nbGUyIiwgIl90cmF2ZXJzZSIsICJieXRlT2Zmc2V0IiwgIl9yYXljYXN0IiwgIl94eXpGaWVsZHMiLCAiX3JheWNhc3RGaXJzdCIsICJCb3gzIiwgIk1hdHJpeDQiLCAiYm91bmRpbmdCb3giLCAiQm94MyIsICJ0cmlhbmdsZSIsICJ0cmlhbmdsZTIiLCAiaW52ZXJ0ZWRNYXQiLCAiTWF0cml4NCIsICJvYmIiLCAib2JiMiIsICJfaW50ZXJzZWN0c0dlb21ldHJ5IiwgIk1hdHJpeDQiLCAiVmVjdG9yMyIsICJ0ZW1wTWF0cml4IiwgIk1hdHJpeDQiLCAib2JiIiwgIm9iYjIiLCAidGVtcDEiLCAiVmVjdG9yMyIsICJ0ZW1wMiIsICJ0ZW1wMyIsICJ0ZW1wNCIsICJ0cmlhbmdsZSIsICJ0cmlhbmdsZTIiLCAiVmVjdG9yMyIsICJNYXRyaXg0IiwgIkJ1ZmZlckF0dHJpYnV0ZSIsICJyb290cyIsICJ0cmlhbmdsZSIsICJ0cmlhbmdsZTIiLCAiYm94IiwgIlJFVklTSU9OIiwgIlJFVklTSU9OIiwgImwiLCAiVEhSRUUiLCAiY2FudmFzIiwgInIiLCAidGFyZ2V0VngiLCAidGFyZ2V0VnoiLCAiYmxlbmQiLCAiZ3JvdW5kWSJdCn0K
