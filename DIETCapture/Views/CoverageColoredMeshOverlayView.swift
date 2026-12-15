// CoverageColoredMeshOverlayView.swift
// ReScan
//
// ARKit mesh over the live RGB feed, colored by multi-view LiDAR coverage.

import SwiftUI
import ARKit
import SceneKit

struct CoverageColoredMeshOverlayView: UIViewRepresentable {
    let session: ARSession
    let tracker: CoverageTracker
    var displayGeneration: Int = 0

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView(frame: .zero)
        view.session = session
        view.delegate = context.coordinator
        view.isOpaque = false
        view.backgroundColor = .clear
        view.autoenablesDefaultLighting = false
        view.pointOfView = nil
        let scene = SCNScene()
        scene.background.contents = UIColor.clear
        view.scene = scene
        context.coordinator.attach(view: view, session: session)
        return view
    }

    func updateUIView(_ uiView: ARSCNView, context: Context) {
        context.coordinator.tracker = tracker
        context.coordinator.session = session
        context.coordinator.resetStickyStateIfNeeded(generation: displayGeneration)
    }

    static func dismantleUIView(_ uiView: ARSCNView, coordinator: Coordinator) {
        coordinator.stop()
    }

    func makeCoordinator() -> Coordinator {
        Coordinator(tracker: tracker, session: session)
    }

    final class Coordinator: NSObject, ARSCNViewDelegate {
        var tracker: CoverageTracker
        weak var session: ARSession?
        private weak var view: ARSCNView?
        private var anchorTint: [UUID: UIColor] = [:]
        private var anchorPeakStat: [UUID: (UInt8, UInt16)] = [:]
        private var worldPeakStat: [WorldPeakKey: (UInt8, UInt16)] = [:]
        private var meshNodes: [UUID: SCNNode] = [:]
        private var stickyGeneration: Int = -1
        private var tintTimer: Timer?
        private var isRefreshingTints = false
        private let tintInterval: TimeInterval = 0.22

        private struct WorldPeakKey: Hashable {
            let x: Int32
            let y: Int32
            let z: Int32
        }

        init(tracker: CoverageTracker, session: ARSession) {
            self.tracker = tracker
            self.session = session
        }

        func attach(view: ARSCNView, session: ARSession) {
            self.view = view
            self.session = session
            anchorTint.removeAll()
            anchorPeakStat.removeAll()
            worldPeakStat.removeAll()
            meshNodes.removeAll()
            tintTimer = Timer.scheduledTimer(withTimeInterval: tintInterval, repeats: true) { [weak self] _ in
                self?.refreshAnchorTints()
            }
        }

        func stop() {
            tintTimer?.invalidate()
            tintTimer = nil
        }

        func renderer(_ renderer: SCNSceneRenderer, nodeFor anchor: ARAnchor) -> SCNNode? {
            guard let meshAnchor = anchor as? ARMeshAnchor else { return nil }
            let node = SCNNode()
            applyTopology(meshAnchor, to: node, anchorID: anchor.identifier)
            meshNodes[anchor.identifier] = node
            return node
        }

        func renderer(_ renderer: SCNSceneRenderer, didUpdate node: SCNNode, for anchor: ARAnchor) {
            guard let meshAnchor = anchor as? ARMeshAnchor else { return }
            meshNodes[anchor.identifier] = node
            applyTopology(meshAnchor, to: node, anchorID: anchor.identifier)
        }

        private func makeCoverageMaterial(tint: UIColor?) -> SCNMaterial {
            let material = SCNMaterial()
            material.lightingModel = .constant
            material.isDoubleSided = true
            material.writesToDepthBuffer = false
            material.readsFromDepthBuffer = false
            material.diffuse.contents = tint ?? UIColor(white: 0.92, alpha: 0.48)
            return material
        }

        private func applyTopology(_ meshAnchor: ARMeshAnchor, to node: SCNNode, anchorID: UUID) {
            let geometry = SCNGeometry(meshAnchor: meshAnchor)
            let tint = anchorTint[anchorID]
            if let existing = node.geometry?.materials.first {
                geometry.materials = [existing]
            } else {
                geometry.materials = [makeCoverageMaterial(tint: tint)]
            }
            node.geometry = geometry
            if let tint = anchorTint[anchorID], let material = node.geometry?.materials.first {
                material.diffuse.contents = tint
            }
        }

        private func refreshAnchorTints() {
            guard !isRefreshingTints else { return }
            guard let session else { return }
            guard let frame = session.currentFrame else { return }
            let anchors = frame.anchors.compactMap { $0 as? ARMeshAnchor }
            guard !anchors.isEmpty else { return }

            let anchorSamples: [(ARMeshAnchor, [SIMD3<Float>])] = anchors.map { anchor in
                (anchor, CoverageMeshGeometry.stratifiedSamplePositions(of: anchor, bins: 7))
            }
            var allPoints: [SIMD3<Float>] = []
            allPoints.reserveCapacity(anchorSamples.count * 5)
            for (_, points) in anchorSamples {
                allPoints.append(contentsOf: points)
            }

            isRefreshingTints = true
            let voxelSize = tracker.voxelSize
            DispatchQueue.global(qos: .userInitiated).async { [weak self] in
                guard let self else { return }
                // No camera "facing" hint — display uses fused peaks only (stable while moving).
                let allStats = self.tracker.coverageStatsForMeshOverlay(positions: allPoints)
                var cursor = 0
                struct Pending {
                    let anchorID: UUID
                    let worldKey: WorldPeakKey
                    let measured: (UInt8, UInt16)
                }
                var pending: [Pending] = []
                pending.reserveCapacity(anchorSamples.count)

                for (anchor, points) in anchorSamples {
                    let end = cursor + points.count
                    var bestDirection: UInt8 = 0
                    var bestObservation: UInt16 = 0
                    for stat in allStats[cursor..<end] {
                        if stat.directionCount > bestDirection { bestDirection = stat.directionCount }
                        if stat.observationCount > bestObservation { bestObservation = stat.observationCount }
                    }
                    cursor = end

                    let median = points[points.count / 2]
                    let wKey = WorldPeakKey(
                        x: Int32(floor(median.x / voxelSize)),
                        y: Int32(floor(median.y / voxelSize)),
                        z: Int32(floor(median.z / voxelSize))
                    )
                    pending.append(Pending(
                        anchorID: anchor.identifier,
                        worldKey: wKey,
                        measured: (bestDirection, bestObservation)
                    ))
                }

                DispatchQueue.main.async {
                    self.isRefreshingTints = false
                    for item in pending {
                        let priorWorld = self.worldPeakStat[item.worldKey] ?? (0, 0)
                        let priorAnchor = self.anchorPeakStat[item.anchorID] ?? (0, 0)
                        let peak = (
                            max(item.measured.0, max(priorWorld.0, priorAnchor.0)),
                            max(item.measured.1, max(priorWorld.1, priorAnchor.1))
                        )
                        self.worldPeakStat[item.worldKey] = peak
                        self.anchorPeakStat[item.anchorID] = peak

                        let rgba = CoverageMeshGeometry.coverageRGBA(
                            directionCount: peak.0,
                            observationCount: peak.1,
                            meshOverlay: true
                        )
                        let color = UIColor(
                            red: CGFloat(rgba[0]) / 255,
                            green: CGFloat(rgba[1]) / 255,
                            blue: CGFloat(rgba[2]) / 255,
                            alpha: CGFloat(rgba[3]) / 255
                        )
                        self.anchorTint[item.anchorID] = color
                        if let node = self.meshNodes[item.anchorID],
                           let material = node.geometry?.materials.first {
                            material.diffuse.contents = color
                        }
                    }
                }
            }
        }

        func resetStickyStateIfNeeded(generation: Int) {
            guard generation != stickyGeneration else { return }
            stickyGeneration = generation
            anchorTint.removeAll()
            anchorPeakStat.removeAll()
            worldPeakStat.removeAll()
        }
    }
}

// MARK: - Coverage colors + light mesh sampling

enum CoverageMeshGeometry {
    private static let centroidMaxSamples = 512

    /// Several points along the mesh vertical extent (walls are often split into upper/lower anchors).
    static func stratifiedSamplePositions(of meshAnchor: ARMeshAnchor, bins: Int = 5) -> [SIMD3<Float>] {
        let step = max(1, meshAnchor.geometry.vertices.count / 192)
        let positions = worldPositions(from: meshAnchor, indexStride: step)
        guard positions.count >= 2 else {
            return positions.isEmpty ? [.zero] : positions
        }
        let sortedByY = positions.sorted { $0.y < $1.y }
        let last = sortedByY.count - 1
        guard bins > 1 else { return [sortedByY[last / 2]] }
        return (0..<bins).map { bin in
            let t = Float(bin) / Float(bins - 1)
            let index = min(last, max(0, Int(round(t * Float(last)))))
            return sortedByY[index]
        }
    }

    static func worldCentroid(of meshAnchor: ARMeshAnchor) -> SIMD3<Float> {
        let vertexCount = meshAnchor.geometry.vertices.count
        guard vertexCount > 0 else { return .zero }
        let step = max(1, vertexCount / centroidMaxSamples)
        let positions = worldPositions(from: meshAnchor, indexStride: step)
        guard !positions.isEmpty else { return .zero }
        var sum = SIMD3<Float>(repeating: 0)
        for position in positions {
            sum += position
        }
        return sum / Float(positions.count)
    }

    static func coverageRGBA(
        directionCount: UInt8,
        observationCount: UInt16,
        meshOverlay: Bool = false
    ) -> [UInt8] {
        if directionCount == 0, observationCount == 0 {
            return meshOverlay ? [235, 235, 240, 150] : [200, 25, 25, 175]
        }
        let greenThreshold: UInt8 = meshOverlay ? 2 : 3
        if directionCount >= greenThreshold { return [30, 220, 70, 195] }
        if directionCount == 1, observationCount >= 2 { return [255, 195, 0, 185] }
        if directionCount == 1 { return [255, 90, 30, 180] }
        return [200, 35, 35, 180]
    }

    static func worldPositions(from meshAnchor: ARMeshAnchor, indexStride: Int = 1) -> [SIMD3<Float>] {
        let transform = meshAnchor.transform
        let vertices = meshAnchor.geometry.vertices
        let buffer = vertices.buffer.contents()
        let stride = vertices.stride
        let offset = vertices.offset
        let step = max(1, indexStride)
        var positions = [SIMD3<Float>]()
        let sampleCount = (vertices.count + step - 1) / step
        positions.reserveCapacity(sampleCount)

        var index = 0
        while index < vertices.count {
            var local = SIMD3<Float>(repeating: 0)
            memcpy(
                &local,
                buffer.advanced(by: offset + stride * index),
                min(MemoryLayout<SIMD3<Float>>.size, stride)
            )
            let world4 = transform * SIMD4<Float>(local.x, local.y, local.z, 1)
            positions.append(SIMD3<Float>(world4.x, world4.y, world4.z))
            index += step
        }
        return positions
    }
}
