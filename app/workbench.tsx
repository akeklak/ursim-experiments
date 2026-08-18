"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { ColladaLoader } from "three/examples/jsm/loaders/ColladaLoader.js";
import { ArrowDownToLine, ExternalLink, House, MoveRight, RefreshCcw, ScanLine, Square } from "lucide-react";

type Telemetry = {
  q: number[];
  loopHz: number;
  programRunning: boolean;
  urConnected: boolean;
  protectiveStop: boolean;
  robotMode: number;
  mujocoTrackingError: number;
  motionCommanded: boolean;
  timestamp: number;
  experiment: string;
  stopCause: string;
  boxPosition: number[];
  boxQuaternion: number[];
  tcpPosition: number[];
  wrench: number[];
  contactForce: number;
  robotGroundForce: number;
  externalFTActive: boolean;
  dynamicsCouplingActive: boolean;
  dynamicsHookStatus: number;
};

const HOME_Q = [-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0];
const EMPTY: Telemetry = {
  q: HOME_Q,
  loopHz: 0,
  programRunning: false,
  urConnected: false,
  protectiveStop: false,
  robotMode: 0,
  mujocoTrackingError: 0,
  motionCommanded: false,
  timestamp: 0,
  experiment: "idle",
  stopCause: "",
  boxPosition: [0.85, 0.2, 0.08],
  boxQuaternion: [1, 0, 0, 0],
  tcpPosition: [0, 0, 0],
  wrench: [0, 0, 0, 0, 0, 0],
  contactForce: 0,
  robotGroundForce: 0,
  externalFTActive: false,
  dynamicsCouplingActive: false,
  dynamicsHookStatus: 0,
};
const ROBOT_MODES: Record<number, string> = {
  0: "Disconnected", 1: "Confirm safety", 2: "Booting", 3: "Power off",
  4: "Power on", 5: "Idle", 6: "Backdrive", 7: "Running", 8: "Updating",
};
const EXPERIMENT_LABELS: Record<string, string> = {
  idle: "Ready",
  homing: "Moving up",
  home: "Home above box",
  slide: "Force mode · sliding",
  press: "Force mode · pressing",
  complete: "Slide complete",
  stop_requested: "Requesting p-stop",
  protective_stop: "Protective stop",
};

type JointNode = { node: THREE.Group; axis: THREE.Vector3 };
type SceneState = {
  joints: JointNode[];
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  box: THREE.Mesh;
  tcpProxy: THREE.Object3D;
  forceArrow: THREE.ArrowHelper;
  colliderVisuals: THREE.Object3D[];
};

function setRpy(object: THREE.Object3D, roll: number, pitch: number, yaw: number) {
  const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), roll);
  const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), pitch);
  const qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
  object.quaternion.copy(qz.multiply(qy).multiply(qx));
}

function UR20Scene({ telemetry, resetKey, showColliders }: { telemetry: Telemetry; resetKey: number; showColliders: boolean }) {
  const mountRef = useRef<HTMLDivElement>(null);
  const qRef = useRef(telemetry.q);
  const physicsRef = useRef(telemetry);
  const showCollidersRef = useRef(showColliders);
  const sceneRef = useRef<SceneState | null>(null);
  const [loaded, setLoaded] = useState(0);
  const [loadError, setLoadError] = useState("");

  useEffect(() => {
    qRef.current = telemetry.q;
    physicsRef.current = telemetry;
  }, [telemetry]);

  useEffect(() => {
    const current = sceneRef.current;
    if (!current) return;
    current.camera.position.set(2.65, 1.85, 2.55);
    current.controls.target.set(0.45, 0.48, -0.05);
    current.controls.update();
  }, [resetKey]);

  useEffect(() => {
    showCollidersRef.current = showColliders;
    sceneRef.current?.colliderVisuals.forEach((visual) => {
      visual.visible = showColliders;
    });
  }, [showColliders]);

  useEffect(() => {
    const mount = mountRef.current;
    if (!mount) return;
    let disposed = false;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#e9e9e5");
    scene.fog = new THREE.Fog("#e9e9e5", 4.2, 8);
    const camera = new THREE.PerspectiveCamera(35, 1, 0.01, 30);
    camera.position.set(2.65, 1.85, 2.55);
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    renderer.domElement.setAttribute("aria-label", "Textured UR20 following URSim actual joint positions");
    mount.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0.45, 0.48, -0.05);
    controls.minDistance = 1.1;
    controls.maxDistance = 6;

    scene.add(new THREE.HemisphereLight("#ffffff", "#555b5c", 2.3));
    const key = new THREE.DirectionalLight("#ffffff", 3.6);
    key.position.set(2.5, 4, 2);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.left = -2.5;
    key.shadow.camera.right = 2.5;
    key.shadow.camera.top = 2.5;
    key.shadow.camera.bottom = -2.5;
    scene.add(key);

    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(5, 5),
      new THREE.MeshStandardMaterial({ color: "#d0d0ca", roughness: 0.98 }),
    );
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    scene.add(floor);
    const grid = new THREE.GridHelper(5, 50, "#acafab", "#c3c4bf");
    grid.position.y = 0.002;
    (grid.material as THREE.Material).transparent = true;
    (grid.material as THREE.Material).opacity = 0.43;
    scene.add(grid);

    const box = new THREE.Mesh(
      new THREE.BoxGeometry(0.18, 0.16, 0.18),
      new THREE.MeshStandardMaterial({ color: "#e96b1b", roughness: 0.64 }),
    );
    box.castShadow = true;
    box.receiveShadow = true;
    scene.add(box);
    const colliderVisuals: THREE.Object3D[] = [];
    const boxCollider = new THREE.Mesh(
      new THREE.BoxGeometry(0.184, 0.164, 0.184),
      new THREE.MeshBasicMaterial({ color: "#ff8a3d", wireframe: true, transparent: true, opacity: 0.72 }),
    );
    box.add(boxCollider);
    colliderVisuals.push(boxCollider);

    // The MuJoCo TCP proxy is a collision abstraction, not visible geometry.
    const tcpProxy = new THREE.Object3D();
    scene.add(tcpProxy);
    const groundCollider = new THREE.Mesh(
      new THREE.PlaneGeometry(4.6, 4.6, 10, 10),
      new THREE.MeshBasicMaterial({ color: "#2389a0", wireframe: true, transparent: true, opacity: 0.16 }),
    );
    groundCollider.rotation.x = -Math.PI / 2;
    groundCollider.position.y = 0.004;
    scene.add(groundCollider);
    colliderVisuals.push(groundCollider);
    colliderVisuals.forEach((visual) => { visual.visible = showCollidersRef.current; });
    const forceArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0, "#d83c2f", 0.045, 0.024);
    forceArrow.visible = false;
    scene.add(forceArrow);

    const root = new THREE.Group();
    root.rotation.x = -Math.PI / 2;
    scene.add(root);
    const baseLink = new THREE.Group();
    setRpy(baseLink, 0, 0, Math.PI);
    root.add(baseLink);

    const joints: JointNode[] = [];
    const jointBody = (
      parent: THREE.Group,
      xyz: [number, number, number],
      rpy: [number, number, number],
    ) => {
      const origin = new THREE.Group();
      origin.position.set(...xyz);
      setRpy(origin, ...rpy);
      parent.add(origin);
      const articulation = new THREE.Group();
      origin.add(articulation);
      joints.push({ node: articulation, axis: new THREE.Vector3(0, 0, 1) });
      return articulation;
    };

    // Nominal calibration from Universal Robots' official UR20 description.
    const shoulder = jointBody(baseLink, [0, 0, 0.2363], [0, 0, 0]);
    const upper = jointBody(shoulder, [0, 0, 0], [Math.PI / 2, 0, 0]);
    const forearm = jointBody(upper, [-0.862, 0, 0], [0, 0, 0]);
    const wrist1 = jointBody(forearm, [-0.7287, 0, 0.201], [0, 0, 0]);
    const wrist2 = jointBody(wrist1, [0, -0.1593, 0], [Math.PI / 2, 0, 0]);
    const wrist3 = jointBody(wrist2, [0, 0.1543, 0], [Math.PI / 2, Math.PI, Math.PI]);

    // MuJoCo uses this same cylinder for the active J6/box/floor contact. Its
    // flat end is coincident with the flange and the body runs back over the
    // final cylindrical robot section.
    const j6Collider = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, 0.14, 32, 1, false),
      new THREE.MeshBasicMaterial({ color: "#08b8d5", wireframe: true, transparent: true, opacity: 0.82 }),
    );
    j6Collider.rotation.x = Math.PI / 2;
    j6Collider.position.z = -0.07;
    j6Collider.visible = showCollidersRef.current;
    wrist3.add(j6Collider);
    colliderVisuals.push(j6Collider);

    const links = [
      { file: "base", parent: baseLink, xyz: [0, 0, 0], rpy: [0, 0, Math.PI] },
      { file: "shoulder", parent: shoulder, xyz: [0, 0, 0], rpy: [0, 0, Math.PI] },
      { file: "upperarm", parent: upper, xyz: [0, 0, 0.26], rpy: [Math.PI / 2, 0, -Math.PI / 2] },
      { file: "forearm", parent: forearm, xyz: [0, 0, 0.043], rpy: [Math.PI / 2, 0, -Math.PI / 2] },
      { file: "wrist1", parent: wrist1, xyz: [0, 0, -0.0775], rpy: [Math.PI / 2, 0, 0] },
      { file: "wrist2", parent: wrist2, xyz: [0, 0, -0.0749], rpy: [0, 0, 0] },
      { file: "wrist3", parent: wrist3, xyz: [0, 0, -0.07], rpy: [Math.PI / 2, 0, 0] },
    ] as const;

    joints.forEach((joint, index) => joint.node.quaternion.setFromAxisAngle(joint.axis, qRef.current[index] ?? 0));
    sceneRef.current = { joints, camera, controls, box, tcpProxy, forceArrow, colliderVisuals };

    const loader = new ColladaLoader();
    loader.setResourcePath("/ur20/visual/");
    Promise.all(links.map(async (link) => {
      const collada = await loader.loadAsync(`/ur20/visual/${link.file}.dae`);
      if (disposed) return;
      // The robot root performs Z-up to Y-up, so undo the loader's local copy.
      collada.scene.rotation.set(0, 0, 0);
      collada.scene.traverse((child) => {
        if (child instanceof THREE.Mesh) {
          child.castShadow = true;
          child.receiveShadow = true;
          const materials = Array.isArray(child.material) ? child.material : [child.material];
          materials.forEach((material) => {
            if ((material instanceof THREE.MeshStandardMaterial || material instanceof THREE.MeshPhongMaterial) && material.map) {
              material.map.colorSpace = THREE.SRGBColorSpace;
            }
          });
        }
      });
      const visual = new THREE.Group();
      visual.position.set(...link.xyz);
      setRpy(visual, ...link.rpy);
      visual.add(collada.scene);
      link.parent.add(visual);
      setLoaded((count) => count + 1);
    })).catch((error: unknown) => {
      if (!disposed) setLoadError(error instanceof Error ? error.message : "UR20 mesh load failed");
    });

    const resize = () => {
      const width = mount.clientWidth;
      const height = mount.clientHeight;
      renderer.setSize(width, height, false);
      camera.aspect = width / Math.max(height, 1);
      camera.updateProjectionMatrix();
    };
    const observer = new ResizeObserver(resize);
    observer.observe(mount);
    resize();
    const renderedQ = qRef.current.slice();
    const clock = new THREE.Clock();
    const frameTransform = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
    const inverseFrameTransform = frameTransform.clone().invert();
    const targetBoxPosition = new THREE.Vector3();
    const targetBoxQuaternion = new THREE.Quaternion();
    let frame = 0;
    const animate = () => {
      const deltaTime = Math.min(clock.getDelta(), 0.05);
      joints.forEach((joint, index) => {
        renderedQ[index] = THREE.MathUtils.damp(
          renderedQ[index] ?? 0,
          qRef.current[index] ?? 0,
          24,
          deltaTime,
        );
        joint.node.quaternion.setFromAxisAngle(joint.axis, renderedQ[index]);
      });
      const state = physicsRef.current;
      targetBoxPosition.set(state.boxPosition[0], state.boxPosition[2], -state.boxPosition[1]);
      box.position.lerp(targetBoxPosition, 1 - Math.exp(-24 * deltaTime));
      targetBoxQuaternion
        .set(state.boxQuaternion[1], state.boxQuaternion[2], state.boxQuaternion[3], state.boxQuaternion[0])
        .premultiply(frameTransform)
        .multiply(inverseFrameTransform);
      box.quaternion.slerp(targetBoxQuaternion, 1 - Math.exp(-24 * deltaTime));
      tcpProxy.position.set(state.tcpPosition[0], state.tcpPosition[2], -state.tcpPosition[1]);
      const force = new THREE.Vector3(state.wrench[0], state.wrench[2], -state.wrench[1]);
      const forceMagnitude = force.length();
      forceArrow.visible = forceMagnitude > 1;
      if (forceArrow.visible) {
        forceArrow.position.copy(tcpProxy.position);
        forceArrow.setDirection(force.normalize());
        forceArrow.setLength(Math.min(0.42, 0.045 + forceMagnitude / 650), 0.045, 0.024);
      }
      controls.update();
      renderer.render(scene, camera);
      frame = requestAnimationFrame(animate);
    };
    animate();

    return () => {
      disposed = true;
      cancelAnimationFrame(frame);
      observer.disconnect();
      controls.dispose();
      scene.traverse((object) => {
        if (object instanceof THREE.Mesh) {
          object.geometry.dispose();
          const materials = Array.isArray(object.material) ? object.material : [object.material];
          materials.forEach((material) => material.dispose());
        }
      });
      renderer.dispose();
      renderer.domElement.remove();
      sceneRef.current = null;
    };
  }, []);

  return (
    <div className="viz-stage">
      <div ref={mountRef} className="three-mount" />
      {loaded < 7 && !loadError && <div className="loading-model">Loading official UR20 · {loaded}/7</div>}
      {loadError && <div className="loading-model error">{loadError}</div>}
    </div>
  );
}

type ForceSample = { time: number; force: number; axes: [number, number, number] };
type ForceEvent = { time: number; label: string; color: string };

function ForceHistory({ telemetry }: { telemetry: Telemetry }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const telemetryRef = useRef(telemetry);

  useEffect(() => {
    telemetryRef.current = telemetry;
  }, [telemetry]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const context = canvas.getContext("2d");
    if (!context) return;

    const windowSeconds = 12;
    const samples: ForceSample[] = [];
    const events: ForceEvent[] = [];
    let lastSampleTime = 0;
    let lastExperiment = telemetryRef.current.experiment;
    let frame = 0;
    let width = 0;
    let height = 0;
    let pixelRatio = 1;

    const resize = () => {
      const bounds = canvas.getBoundingClientRect();
      width = Math.max(1, bounds.width);
      height = Math.max(1, bounds.height);
      pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
      canvas.width = Math.round(width * pixelRatio);
      canvas.height = Math.round(height * pixelRatio);
    };

    const line = (
      values: (sample: ForceSample) => number,
      color: string,
      plot: { left: number; top: number; width: number; height: number },
      now: number,
      min: number,
      max: number,
      lineWidth = 1.4,
    ) => {
      context.beginPath();
      let started = false;
      samples.forEach((sample) => {
        const x = plot.left + ((sample.time - (now - windowSeconds)) / windowSeconds) * plot.width;
        if (x < plot.left) return;
        const normalized = (values(sample) - min) / Math.max(max - min, 1e-6);
        const y = plot.top + (1 - normalized) * plot.height;
        if (!started) {
          context.moveTo(x, y);
          started = true;
        } else {
          context.lineTo(x, y);
        }
      });
      context.strokeStyle = color;
      context.lineWidth = lineWidth;
      context.stroke();
    };

    const draw = (now: number) => {
      context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
      context.clearRect(0, 0, width, height);
      context.fillStyle = "#f8f8f5";
      context.fillRect(0, 0, width, height);

      const pad = 13;
      const header = 25;
      const gap = 25;
      const plotHeight = Math.max(35, (height - header - gap - 18) / 2);
      const topPlot = { left: pad + 28, top: header, width: width - pad * 2 - 28, height: plotHeight };
      const axisPlot = { ...topPlot, top: header + plotHeight + gap };
      const peak = samples.reduce((maximum, sample) => Math.max(maximum, sample.force), 0);
      const latest = samples.at(-1)?.force ?? 0;
      const forceMax = Math.max(250, Math.ceil(peak / 50) * 50);
      const axisPeak = samples.reduce(
        (maximum, sample) => Math.max(maximum, ...sample.axes.map((value) => Math.abs(value))),
        0,
      );
      const axisMax = Math.max(50, Math.ceil(axisPeak / 25) * 25);

      context.font = "8px ui-monospace, SFMono-Regular, Menlo, monospace";
      context.fillStyle = "#7f8480";
      context.fillText("12 S HISTORY", pad, 13);
      context.textAlign = "right";
      context.fillStyle = "#313634";
      context.fillText(`NOW ${latest.toFixed(1)} N   PEAK ${peak.toFixed(1)} N`, width - pad, 13);
      context.textAlign = "left";

      const grid = (plot: typeof topPlot, min: number, max: number) => {
        context.strokeStyle = "rgba(45,52,49,.10)";
        context.lineWidth = 1;
        for (let index = 0; index <= 4; index += 1) {
          const y = plot.top + (index / 4) * plot.height;
          context.beginPath();
          context.moveTo(plot.left, y);
          context.lineTo(plot.left + plot.width, y);
          context.stroke();
        }
        for (let index = 0; index <= 6; index += 1) {
          const x = plot.left + (index / 6) * plot.width;
          context.beginPath();
          context.moveTo(x, plot.top);
          context.lineTo(x, plot.top + plot.height);
          context.stroke();
        }
        context.fillStyle = "#929691";
        context.font = "7px ui-monospace, SFMono-Regular, Menlo, monospace";
        context.textAlign = "right";
        context.fillText(max.toFixed(0), plot.left - 5, plot.top + 3);
        context.fillText(min.toFixed(0), plot.left - 5, plot.top + plot.height + 2);
        context.textAlign = "left";
      };
      grid(topPlot, 0, forceMax);
      grid(axisPlot, -axisMax, axisMax);

      const thresholdY = topPlot.top + (1 - 220 / forceMax) * topPlot.height;
      context.setLineDash([4, 4]);
      context.strokeStyle = "rgba(190,91,55,.7)";
      context.beginPath();
      context.moveTo(topPlot.left, thresholdY);
      context.lineTo(topPlot.left + topPlot.width, thresholdY);
      context.stroke();
      context.setLineDash([]);
      context.fillStyle = "#aa5439";
      context.fillText("220 N", topPlot.left + 5, thresholdY - 4);

      line((sample) => sample.force, "#087f99", topPlot, now, 0, forceMax, 1.8);
      line((sample) => sample.axes[0], "#327a68", axisPlot, now, -axisMax, axisMax);
      line((sample) => sample.axes[1], "#8569a6", axisPlot, now, -axisMax, axisMax);
      line((sample) => sample.axes[2], "#d16b3f", axisPlot, now, -axisMax, axisMax, 1.7);

      context.font = "7px ui-monospace, SFMono-Regular, Menlo, monospace";
      context.fillStyle = "#626864";
      context.fillText("J6 RESULTANT", topPlot.left, topPlot.top - 6);
      context.fillText("WORLD AXES", axisPlot.left, axisPlot.top - 6);
      const legends = [["FX", "#327a68"], ["FY", "#8569a6"], ["FZ", "#d16b3f"]] as const;
      legends.forEach(([label, color], index) => {
        const x = axisPlot.left + 82 + index * 30;
        context.fillStyle = color;
        context.fillRect(x, axisPlot.top - 11, 8, 2);
        context.fillText(label, x + 11, axisPlot.top - 6);
      });

      events.forEach((event) => {
        const x = topPlot.left + ((event.time - (now - windowSeconds)) / windowSeconds) * topPlot.width;
        if (x < topPlot.left || x > topPlot.left + topPlot.width) return;
        context.strokeStyle = event.color;
        context.lineWidth = event.label === "P-STOP" ? 1.6 : 1;
        context.beginPath();
        context.moveTo(x, topPlot.top);
        context.lineTo(x, axisPlot.top + axisPlot.height);
        context.stroke();
        context.save();
        context.translate(x + 3, topPlot.top + 9);
        context.rotate(-Math.PI / 2);
        context.fillStyle = event.color;
        context.font = "7px ui-monospace, SFMono-Regular, Menlo, monospace";
        context.fillText(event.label, 0, 0);
        context.restore();
      });
    };

    const animate = () => {
      const now = performance.now() / 1000;
      if (now - lastSampleTime >= 1 / 30) {
        lastSampleTime = now;
        const state = telemetryRef.current;
        samples.push({
          time: now,
          force: state.contactForce,
          axes: [state.wrench[0] ?? 0, state.wrench[1] ?? 0, state.wrench[2] ?? 0],
        });
        while (samples.length && samples[0].time < now - windowSeconds) samples.shift();

        if (state.experiment !== lastExperiment) {
          const event = state.experiment === "home"
            ? { label: "HOME", color: "#327a68" }
            : state.experiment === "press"
              ? { label: "PRESS", color: "#d16b3f" }
              : state.experiment === "stop_requested"
                ? { label: "P-STOP", color: "#bd3f35" }
                : null;
          if (event) events.push({ time: now, ...event });
          lastExperiment = state.experiment;
        }
        while (events.length && events[0].time < now - windowSeconds) events.shift();
      }
      draw(now);
      frame = requestAnimationFrame(animate);
    };

    const observer = new ResizeObserver(resize);
    observer.observe(canvas);
    resize();
    animate();
    return () => {
      cancelAnimationFrame(frame);
      observer.disconnect();
    };
  }, []);

  return <canvas ref={canvasRef} className="force-history-canvas" aria-label="Twelve second MuJoCo J6 force history with Home, Press, and protective-stop markers" />;
}

export default function Workbench() {
  const [telemetry, setTelemetry] = useState<Telemetry>(EMPTY);
  const [bridgeOnline, setBridgeOnline] = useState(false);
  const [resetKey, setResetKey] = useState(0);
  const [showColliders, setShowColliders] = useState(false);
  const socketRef = useRef<WebSocket | null>(null);

  useEffect(() => {
    let active = true;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const connect = () => {
      if (!active) return;
      const socket = new WebSocket("ws://localhost:8000/ws");
      socketRef.current = socket;
      socket.onopen = () => active && setBridgeOnline(true);
      socket.onmessage = (event) => {
        if (!active) return;
        const payload = JSON.parse(event.data) as { type: string; data?: Telemetry; message?: string };
        if (payload.type === "telemetry" && payload.data?.q?.length === 6) {
          setTelemetry({ ...EMPTY, ...payload.data });
        }
      };
      socket.onerror = () => socket.close();
      socket.onclose = () => {
        if (!active) return;
        setBridgeOnline(false);
        timer = setTimeout(connect, 1200);
      };
    };
    connect();
    return () => {
      active = false;
      if (timer) clearTimeout(timer);
      socketRef.current?.close();
    };
  }, []);

  const send = useCallback((type: "home" | "slide" | "press" | "stop" | "reset") => {
    if (socketRef.current?.readyState === WebSocket.OPEN) socketRef.current.send(JSON.stringify({ type }));
  }, []);
  const connected = bridgeOnline && telemetry.urConnected;
  const mode = ROBOT_MODES[telemetry.robotMode] ?? `Mode ${telemetry.robotMode}`;
  const experimentLabel = EXPERIMENT_LABELS[telemetry.experiment] ?? telemetry.experiment;
  const atHome = telemetry.tcpPosition[2] >= 0.405
    && !telemetry.motionCommanded
    && !telemetry.protectiveStop;

  return (
    <main className="twin-shell">
      <div className="left-stack">
        <section className="split-pane ursim-pane">
          <header className="pane-bar">
            <div><span className="pane-index">01</span><strong>URSim</strong><small>UR20 · PolyScope</small></div>
            <a href="http://localhost:6080/vnc.html?host=localhost&port=6080" target="_blank" rel="noreferrer" title="Open URSim"><ExternalLink size={14} /></a>
          </header>
          <iframe
            className="ursim-frame"
            title="UR20 URSim PolyScope"
            src="http://localhost:6080/vnc.html?host=localhost&port=6080&autoconnect=1&resize=scale&quality=6"
            allow="clipboard-read; clipboard-write"
          />
        </section>
        <section className="split-pane force-pane">
          <header className="pane-bar">
            <div><span className="pane-index">03</span><strong>MuJoCo forces</strong><small>J6 · 12 second live trace</small></div>
            <span className={`force-state ${telemetry.protectiveStop || telemetry.experiment === "stop_requested" ? "stopped" : ""}`}>
              {telemetry.contactForce.toFixed(1)} N
            </span>
          </header>
          <div className="force-history"><ForceHistory telemetry={telemetry} /></div>
        </section>
      </div>

      <section className="split-pane viz-pane">
        <header className="pane-bar">
          <div><span className="pane-index">02</span><strong>Three.js</strong><small>Official UR20 mesh · MuJoCo actual_q</small></div>
          <div className="viz-actions">
            <span className={`status-dot ${connected ? "online" : ""}`}><i />{connected ? `${telemetry.loopHz.toFixed(0)} Hz` : "RTDE offline"}</span>
            <button className={`action-button home-button ${atHome ? "at-home" : ""}`} onClick={() => send("home")} title="Move straight up to Home"><House size={13} /><span>{atHome ? "AT HOME" : "Home"}</span></button>
            <button className="action-button" onClick={() => send("slide")} title="Apply force along ground X"><MoveRight size={13} /><span>Slide</span></button>
            <button className="action-button press" onClick={() => send("press")} title="Apply force straight down"><ArrowDownToLine size={13} /><span>Press</span></button>
            <button onClick={() => send("stop")} title="Stop contact experiment"><Square size={11} fill="currentColor" /></button>
            <button className={`collider-toggle ${showColliders ? "active" : ""}`} onClick={() => setShowColliders((shown) => !shown)} title="Show active collision volumes"><ScanLine size={13} /></button>
            <button onClick={() => setResetKey((key) => key + 1)} title="Reset camera"><RefreshCcw size={13} /></button>
          </div>
        </header>
        <div className="viz-wrap">
          <UR20Scene telemetry={telemetry} resetKey={resetKey} showColliders={showColliders} />
          <div className="sync-overlay">
            <span className={telemetry.protectiveStop ? "stopped" : ""}><i className={connected && !telemetry.protectiveStop ? "online" : ""} /> {connected ? `${mode} · ${experimentLabel}` : "Waiting for URSim"}</span>
          </div>
          <div className={`home-indicator ${atHome ? "at-home" : ""}`}>
            <House size={15} />
            <div><strong>{atHome ? "AT HOME" : "AWAY FROM HOME"}</strong><small>J6 Z {(telemetry.tcpPosition[2] * 1000).toFixed(0)} mm</small></div>
          </div>
          <div className={`force-overlay ${telemetry.protectiveStop ? "stopped" : ""}`}>
            <div><span>TCP contact</span><strong>{telemetry.contactForce.toFixed(1)} N</strong></div>
            <div><span>MuJoCo box</span><strong>{((telemetry.boxPosition[0] - 0.85) * 1000).toFixed(0)} mm</strong></div>
            <div><span>Controller</span><strong>{telemetry.stopCause || (telemetry.protectiveStop ? "Protective stop" : telemetry.dynamicsHookStatus === 3 ? "Joint dynamics contact" : telemetry.dynamicsCouplingActive ? "Joint dynamics armed" : telemetry.externalFTActive ? "Native F/T armed" : "F/T stream offline")}</strong></div>
          </div>
        </div>
      </section>
    </main>
  );
}
