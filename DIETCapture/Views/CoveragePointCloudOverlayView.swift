// CoveragePointCloudOverlayView.swift
// ReScan
//
// Transparent SCN overlay for live scan map (Echo3 white layout or multi-view colors).

import SwiftUI
import ARKit
import SceneKit

struct CoveragePointCloudOverlayView: UIViewRepresentable {
    let session: ARSession
    let tracker: CoverageTracker

    func makeUIView(context: Context) -> SCNView {
        let view = SCNView(frame: .zero)
        view.isOpaque = false
        view.backgroundColor = .clear
        let scene = SCNScene()
        scene.background.contents = UIColor.clear
        view.scene = scene
        view.autoenablesDefaultLighting = false
        view.allowsCameraControl = false
        view.antialiasingMode = .multisampling2X
        context.coordinator.attach(to: view, session: session)
        return view
    }

    func updateUIView(_ uiView: SCNView, context: Context) {
        context.coordinator.tracker = tracker
        context.coordinator.session = session
    }

    static func dismantleUIView(_ uiView: SCNView, coordinator: Coordinator) {
        coordinator.stop()
    }

    func makeCoordinator() -> Coordinator {
        Coordinator(tracker: tracker, session: session)
    }

    final class Coordinator: NSObject {
        var tracker: CoverageTracker
        weak var session: ARSession?
        private weak var view: SCNView?
        private let pointNode = SCNNode()
        private let cameraNode = SCNNode()
        private var displayLink: CADisplayLink?

        init(tracker: CoverageTracker, session: ARSession) {
            self.tracker = tracker
            self.session = session
        }

        func attach(to view: SCNView, session: ARSession) {
            self.view = view
            self.session = session

            let camera = SCNCamera()
            camera.zNear = 0.01
            camera.zFar = 100
            cameraNode.camera = camera
            guard let scene = view.scene else { return }
            scene.rootNode.addChildNode(cameraNode)
            view.pointOfView = cameraNode
            scene.rootNode.addChildNode(pointNode)

            let link = CADisplayLink(target: self, selector: #selector(tick))
            link.preferredFrameRateRange = CAFrameRateRange(minimum: 8, maximum: 15, preferred: 12)
            link.add(to: .main, forMode: .common)
            displayLink = link
            tick()
        }

        func stop() {
            displayLink?.invalidate()
            displayLink = nil
        }

        @objc private func tick() {
            syncCamera()
            let style = AppSettings.shared.coverageVisualStyle
            let maxSamples = style == .echo3 ? 55_000 : 35_000
            let snapshot = tracker.snapshot(maxSamples: maxSamples)
            pointNode.geometry = Self.makeGeometry(samples: snapshot.samples, style: style)
        }

        private func syncCamera() {
            guard let frame = session?.currentFrame else { return }
            cameraNode.simdTransform = frame.camera.transform
        }

        private static func makeGeometry(
            samples: [CoverageSample],
            style: AppSettings.CoverageVisualStyle
        ) -> SCNGeometry? {
            guard !samples.isEmpty else { return nil }
            let vertices = samples.map { SCNVector3($0.position.x, $0.position.y, $0.position.z) }
            var colors = [UInt8]()
            colors.reserveCapacity(samples.count * 4)

            switch style {
            case .echo3:
                for sample in samples {
                    let brightness = UInt8(min(255, 145 + Int(sample.observationCount) * 4))
                    let alpha: UInt8 = sample.observationCount >= 2 ? 235 : 200
                    colors.append(contentsOf: [brightness, brightness, brightness, alpha])
                }
            case .meshMultiView, .multiView:
                for sample in samples {
                    if sample.directionCount >= 3 {
                        colors.append(contentsOf: [30, 220, 70, 225])
                    } else if sample.directionCount == 2 {
                        colors.append(contentsOf: [255, 195, 0, 225])
                    } else if sample.observationCount >= 3 {
                        colors.append(contentsOf: [255, 70, 20, 220])
                    } else {
                        colors.append(contentsOf: [190, 15, 20, 210])
                    }
                }
            }

            let vertexSource = SCNGeometrySource(vertices: vertices)
            let colorSource = colors.withUnsafeBytes { bytes in
                SCNGeometrySource(
                    data: Data(bytes),
                    semantic: .color,
                    vectorCount: samples.count,
                    usesFloatComponents: false,
                    componentsPerVector: 4,
                    bytesPerComponent: 1,
                    dataOffset: 0,
                    dataStride: 4
                )
            }
            let indices = (0..<UInt32(samples.count)).map { $0 }
            let element = SCNGeometryElement(indices: indices, primitiveType: .point)

            switch style {
            case .echo3:
                element.pointSize = 4
                element.minimumPointScreenSpaceRadius = 1.5
                element.maximumPointScreenSpaceRadius = 6
            case .meshMultiView, .multiView:
                element.pointSize = 7
                element.minimumPointScreenSpaceRadius = 2
                element.maximumPointScreenSpaceRadius = 9
            }

            let geometry = SCNGeometry(sources: [vertexSource, colorSource], elements: [element])
            let material = SCNMaterial()
            material.lightingModel = .constant
            material.diffuse.contents = UIColor.white
            material.readsFromDepthBuffer = true
            material.writesToDepthBuffer = false
            material.blendMode = style == .echo3 ? .add : .alpha
            geometry.materials = [material]
            return geometry
        }
    }
}
