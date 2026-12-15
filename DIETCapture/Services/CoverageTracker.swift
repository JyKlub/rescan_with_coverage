// CoverageTracker.swift
// ReScan
//
// Lightweight, live angular-coverage fusion for ARKit scene depth.

import Foundation
import ARKit
import simd

struct CoverageSample {
    let position: SIMD3<Float>
    let directionCount: UInt8
    let observationCount: UInt16
}

struct CoverageSnapshot {
    let samples: [CoverageSample]
    let singleDirectionCount: Int
    let twoDirectionCount: Int
    let threePlusDirectionCount: Int

    var totalCount: Int { samples.count }
    var adequateFraction: Float {
        guard totalCount > 0 else { return 0 }
        return Float(threePlusDirectionCount) / Float(totalCount)
    }
}

final class CoverageTracker {
    private struct VoxelKey: Hashable {
        let x: Int32
        let y: Int32
        let z: Int32
    }

    private struct VoxelState {
        var observationCount: UInt16 = 0
        var directionMask: UInt64 = 0
        /// Best multi-view count seen for this voxel (display only — never decreases).
        var peakDirectionCount: UInt8 = 0
    }

    private let queue = DispatchQueue(label: "com.rescan.coverage", qos: .userInitiated)
    private var voxels: [VoxelKey: VoxelState] = [:]
    /// Session-long peak stats for display (never decrements — survives mesh anchor reshuffles).
    private var displayPeakByVoxel: [VoxelKey: (direction: UInt8, observation: UInt16)] = [:]
    private var lastFrameTimestamp: TimeInterval = -.infinity
    private var lastScheduleTime: TimeInterval = -.infinity

    let voxelSize: Float
    let updateInterval: TimeInterval
    let pixelStride: Int
    let minimumConfidence: ARConfidenceLevel
    let maximumDepth: Float

    init(
        voxelSize: Float = 0.05,
        updateRate: Double = 10,
        pixelStride: Int = 4,
        minimumConfidence: ARConfidenceLevel = .medium,
        maximumDepth: Float = 5
    ) {
        self.voxelSize = voxelSize
        self.updateInterval = 1.0 / max(1, updateRate)
        self.pixelStride = max(1, pixelStride)
        self.minimumConfidence = minimumConfidence
        self.maximumDepth = maximumDepth
    }

    func reset() {
        lastScheduleTime = -.infinity
        queue.async { [weak self] in
            self?.voxels.removeAll(keepingCapacity: true)
            self?.displayPeakByVoxel.removeAll(keepingCapacity: true)
            self?.lastFrameTimestamp = -.infinity
        }
    }

    func integrate(frame: ARFrame) {
        guard let sceneDepth = frame.sceneDepth,
              let confidenceMap = sceneDepth.confidenceMap else { return }
        let depthMap = sceneDepth.depthMap
        let timestamp = frame.timestamp
        let pose = frame.camera.transform
        let intrinsics = frame.camera.intrinsics
        let imageResolution = frame.camera.imageResolution

        let style = AppSettings.shared.coverageVisualStyle
        let minInterval = (style == .echo3 || style == .meshMultiView)
            ? (1.0 / 15.0)
            : updateInterval
        guard timestamp - lastScheduleTime >= minInterval else { return }
        lastScheduleTime = timestamp

        queue.async { [weak self] in
            guard let self else { return }
            guard timestamp - self.lastFrameTimestamp >= minInterval else { return }
            self.lastFrameTimestamp = timestamp
            self.integrate(
                depthMap: depthMap,
                confidenceMap: confidenceMap,
                cameraPose: pose,
                intrinsics: intrinsics,
                imageResolution: imageResolution,
                denseCenterBias: style == .meshMultiView
            )
        }
    }

    func snapshot(maxSamples: Int = 35_000) -> CoverageSnapshot {
        queue.sync {
            let stride = max(1, voxels.count / max(1, maxSamples))
            var samples: [CoverageSample] = []
            samples.reserveCapacity(min(voxels.count, maxSamples + 1))
            var single = 0
            var two = 0
            var threePlus = 0

            for (index, item) in voxels.enumerated() {
                let directionCount = Self.displayDirectionCount(for: item.value)
                if directionCount <= 1 { single += 1 }
                else if directionCount == 2 { two += 1 }
                else { threePlus += 1 }

                guard index % stride == 0 else { continue }
                let key = item.key
                let center = SIMD3<Float>(
                    (Float(key.x) + 0.5) * voxelSize,
                    (Float(key.y) + 0.5) * voxelSize,
                    (Float(key.z) + 0.5) * voxelSize
                )
                samples.append(CoverageSample(
                    position: center,
                    directionCount: directionCount,
                    observationCount: item.value.observationCount
                ))
            }

            return CoverageSnapshot(
                samples: samples,
                singleDirectionCount: single,
                twoDirectionCount: two,
                threePlusDirectionCount: threePlus
            )
        }
    }

  /// Coarser horizontal columns so vertically split mesh anchors still see LiDAR fused above/below.
    private static let meshColumnSize: Float = 0.14

    private struct ColumnKey: Hashable {
        let x: Int32
        let z: Int32
    }

    /// Mesh-on-RGB overlay: local voxel search + XZ-column peak (walls/tables split into stacked anchors).
    func coverageStatsForMeshOverlay(
        positions: [SIMD3<Float>]
    ) -> [(directionCount: UInt8, observationCount: UInt16)] {
        queue.sync {
            var columnPeak: [ColumnKey: (direction: UInt8, observation: UInt16)] = [:]
            columnPeak.reserveCapacity(min(displayPeakByVoxel.count, 12_000))

            for (key, peak) in displayPeakByVoxel {
                let worldX = (Float(key.x) + 0.5) * voxelSize
                let worldZ = (Float(key.z) + 0.5) * voxelSize
                let col = Self.columnKey(worldX: worldX, worldZ: worldZ)
                let prior = columnPeak[col] ?? (0, 0)
                columnPeak[col] = (
                    max(prior.direction, peak.direction),
                    max(prior.observation, peak.observation)
                )
            }

            return positions.map { position in
                let local = Self.bestStats(
                    near: position,
                    voxelSize: voxelSize,
                    displayPeakByVoxel: displayPeakByVoxel,
                    radius: 5,
                    radiusY: 14,
                    cameraPose: nil,
                    maxDepth: maximumDepth
                )
                let col = Self.columnKey(worldX: position.x, worldZ: position.z)
                var direction = local.directionCount
                var observation = local.observationCount
                for dx in -1...1 {
                    for dz in -1...1 {
                        let neighbor = ColumnKey(x: col.x + Int32(dx), z: col.z + Int32(dz))
                        guard let peak = columnPeak[neighbor] else { continue }
                        if peak.direction > direction { direction = peak.direction }
                        if peak.observation > observation { observation = peak.observation }
                    }
                }
                return (direction, observation)
            }
        }
    }

    private static func columnKey(worldX: Float, worldZ: Float) -> ColumnKey {
        ColumnKey(
            x: Int32(floor(worldX / meshColumnSize)),
            z: Int32(floor(worldZ / meshColumnSize))
        )
    }

    /// Lookup multi-view stats for mesh vertices (neighborhood max — mesh verts rarely sit on voxel centers).
    func coverageStats(forWorldPositions positions: [SIMD3<Float>]) -> [(directionCount: UInt8, observationCount: UInt16)] {
        coverageStats(forWorldPositions: positions, frame: nil)
    }

    /// Optional `frame` enables a “you are looking here” hint when LiDAR voxels are missing (common head-on / near-field).
    func coverageStats(
        forWorldPositions positions: [SIMD3<Float>],
        frame: ARFrame?
    ) -> [(directionCount: UInt8, observationCount: UInt16)] {
        let radius = AppSettings.shared.coverageVisualStyle == .meshMultiView ? 4 : 1
        let cameraPose = frame?.camera.transform
        let maxDepth = AppSettings.shared.coverageVisualStyle == .meshMultiView
            ? Float(AppSettings.shared.defaultMaxDistance)
            : maximumDepth
        return queue.sync {
            positions.map { position in
                return Self.bestStats(
                    near: position,
                    voxelSize: voxelSize,
                    displayPeakByVoxel: displayPeakByVoxel,
                    radius: radius,
                    radiusY: nil,
                    cameraPose: cameraPose,
                    maxDepth: maxDepth
                )
            }
        }
    }

    private static func isFacingSurface(position: SIMD3<Float>, cameraPose: simd_float4x4, maxDepth: Float) -> Bool {
        let cameraPosition = SIMD3<Float>(
            cameraPose.columns.3.x,
            cameraPose.columns.3.y,
            cameraPose.columns.3.z
        )
        let forward = -SIMD3<Float>(
            cameraPose.columns.2.x,
            cameraPose.columns.2.y,
            cameraPose.columns.2.z
        )
        let toPoint = position - cameraPosition
        let distance = simd_length(toPoint)
        guard distance > 0.12, distance <= maxDepth else { return false }
        let alignment = simd_dot(simd_normalize(toPoint), simd_normalize(forward))
        return alignment > 0.72
    }

    private static func displayDirectionCount(for state: VoxelState) -> UInt8 {
        max(state.peakDirectionCount, UInt8(state.directionMask.nonzeroBitCount))
    }

    private static func bestStats(
        near position: SIMD3<Float>,
        voxelSize: Float,
        displayPeakByVoxel: [VoxelKey: (direction: UInt8, observation: UInt16)],
        radius: Int,
        radiusY: Int?,
        cameraPose: simd_float4x4?,
        maxDepth: Float
    ) -> (directionCount: UInt8, observationCount: UInt16) {
        let meshMode = radius > 1
        let ry = radiusY ?? (meshMode ? radius + 2 : radius)
        var bestDirection: UInt8 = 0
        var bestObservation: UInt16 = 0
        for dx in -radius...radius {
            for dy in -ry...ry {
                for dz in -radius...radius {
                    let offset = SIMD3<Float>(Float(dx), Float(dy), Float(dz)) * voxelSize
                    let key = VoxelKey(
                        x: Int32(floor((position.x + offset.x) / voxelSize)),
                        y: Int32(floor((position.y + offset.y) / voxelSize)),
                        z: Int32(floor((position.z + offset.z) / voxelSize))
                    )
                    guard let peak = displayPeakByVoxel[key] else { continue }
                    if peak.direction > bestDirection { bestDirection = peak.direction }
                    if peak.observation > bestObservation { bestObservation = peak.observation }
                }
            }
        }
        if bestDirection == 0, bestObservation == 0,
           let pose = cameraPose,
           isFacingSurface(position: position, cameraPose: pose, maxDepth: maxDepth) {
            return (1, 1)
        }
        return (bestDirection, bestObservation)
    }

    private func voxelKey(for position: SIMD3<Float>) -> VoxelKey {
        VoxelKey(
            x: Int32(floor(position.x / voxelSize)),
            y: Int32(floor(position.y / voxelSize)),
            z: Int32(floor(position.z / voxelSize))
        )
    }

    private func integrate(
        depthMap: CVPixelBuffer,
        confidenceMap: CVPixelBuffer,
        cameraPose: simd_float4x4,
        intrinsics: simd_float3x3,
        imageResolution: CGSize,
        denseCenterBias: Bool = false
    ) {
        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        CVPixelBufferLockBaseAddress(confidenceMap, .readOnly)
        defer {
            CVPixelBufferUnlockBaseAddress(confidenceMap, .readOnly)
            CVPixelBufferUnlockBaseAddress(depthMap, .readOnly)
        }

        guard let depthBase = CVPixelBufferGetBaseAddress(depthMap),
              let confidenceBase = CVPixelBufferGetBaseAddress(confidenceMap) else { return }

        let width = CVPixelBufferGetWidth(depthMap)
        let height = CVPixelBufferGetHeight(depthMap)
        let depthRowStride = CVPixelBufferGetBytesPerRow(depthMap) / MemoryLayout<Float32>.stride
        let confidenceRowStride = CVPixelBufferGetBytesPerRow(confidenceMap)
        let depths = depthBase.assumingMemoryBound(to: Float32.self)
        let confidences = confidenceBase.assumingMemoryBound(to: UInt8.self)

        let scaleX = Float(width) / Float(imageResolution.width)
        let scaleY = Float(height) / Float(imageResolution.height)
        let fx = intrinsics[0, 0] * scaleX
        let fy = intrinsics[1, 1] * scaleY
        let cx = intrinsics[2, 0] * scaleX
        let cy = intrinsics[2, 1] * scaleY
        guard fx > 0, fy > 0 else { return }

        let cameraPosition = SIMD3<Float>(cameraPose.columns.3.x, cameraPose.columns.3.y, cameraPose.columns.3.z)
        var frameDirections: [VoxelKey: UInt64] = [:]
        frameDirections.reserveCapacity((width / pixelStride) * (height / pixelStride))

        let visualStyle = AppSettings.shared.coverageVisualStyle
        let meshMode = visualStyle == .meshMultiView
        let baseStride = (visualStyle == .echo3 || meshMode) ? min(2, pixelStride) : pixelStride
        let minConfidence = meshMode ? ARConfidenceLevel.low : minimumConfidence
        let minDepth: Float = meshMode ? 0.08 : 0.10
        let maxDepth = meshMode ? Float(AppSettings.shared.defaultMaxDistance) : maximumDepth

        // Mesh overlay: fuse depth across the full frame (walls often split into upper/lower anchors;
        // sparse sampling in the lower image band was leaving the bottom half of walls un-tinted).
        let centerMinX = Int(Float(width) * 0.22)
        let centerMaxX = Int(Float(width) * 0.78)
        let centerMinY = Int(Float(height) * 0.12)
        let centerMaxY = height

        for y in 0..<height {
            let inCenterBand = denseCenterBias && y >= centerMinY && y < centerMaxY
            let rowStride = meshMode
                ? 2
                : ((inCenterBand || y % baseStride == 0) ? 1 : baseStride)
            guard y % rowStride == 0 else { continue }
            for x in 0..<width {
                let inCenter = denseCenterBias
                    && x >= centerMinX && x < centerMaxX
                    && y >= centerMinY && y < centerMaxY
                let lowerImageBand = y >= Int(Float(height) * 0.42)
                let sampleStride: Int
                if meshMode {
                    sampleStride = (inCenter || lowerImageBand) ? 2 : 3
                } else {
                    sampleStride = inCenter ? 1 : baseStride
                }
                guard x % sampleStride == 0 else { continue }
                let confidence = confidences[y * confidenceRowStride + x]
                guard Int(confidence) >= minConfidence.rawValue else { continue }
                let depth = depths[y * depthRowStride + x]
                guard depth.isFinite, depth >= minDepth, depth <= maxDepth else { continue }

                // ARKit camera space looks along -Z, with +Y upward.
                let cameraPoint = SIMD4<Float>(
                    (Float(x) - cx) * depth / fx,
                    -(Float(y) - cy) * depth / fy,
                    -depth,
                    1
                )
                let worldPoint4 = cameraPose * cameraPoint
                let worldPoint = SIMD3<Float>(worldPoint4.x, worldPoint4.y, worldPoint4.z)
                let key = voxelKey(for: worldPoint)

                let view = simd_normalize(cameraPosition - worldPoint)
                let azimuth = atan2(view.z, view.x) + .pi
                let elevation = asin(max(-1, min(1, view.y))) + (.pi / 2)
                let azimuthBin = min(11, max(0, Int(azimuth / (2 * .pi) * 12)))
                let elevationBin = min(4, max(0, Int(elevation / .pi * 5)))
                let bit = UInt64(1) << UInt64(elevationBin * 12 + azimuthBin)
                frameDirections[key, default: 0] |= bit
            }
        }

        for (key, mask) in frameDirections {
            var state = voxels[key, default: VoxelState()]
            if state.observationCount < UInt16.max {
                state.observationCount += 1
            }
            state.directionMask |= mask
            let liveCount = UInt8(state.directionMask.nonzeroBitCount)
            state.peakDirectionCount = max(state.peakDirectionCount, liveCount)
            voxels[key] = state

            let direction = Self.displayDirectionCount(for: state)
            let prior = displayPeakByVoxel[key] ?? (0, 0)
            displayPeakByVoxel[key] = (
                max(prior.direction, direction),
                max(prior.observation, state.observationCount)
            )
        }
    }
}
