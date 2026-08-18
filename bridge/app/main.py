from __future__ import annotations

import asyncio
import logging
from contextlib import asynccontextmanager

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

from .runtime import Runtime

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(name)s · %(message)s",
)

runtime = Runtime()


@asynccontextmanager
async def lifespan(_: FastAPI):
    runtime.start()
    yield
    runtime.stop()


app = FastAPI(title="URSim MuJoCo Sync Bridge", version="0.2.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:3000", "http://127.0.0.1:3000"],
    allow_credentials=False,
    allow_methods=["GET"],
    allow_headers=["*"],
)


@app.get("/health")
def health() -> dict:
    telemetry = runtime.snapshot()
    return {
        "status": "ok",
        "ur_connected": telemetry["urConnected"],
        "robot_mode": telemetry["robotMode"],
        "motion_commanded": telemetry["motionCommanded"],
        "experiment": telemetry["experiment"],
        "contact_force": telemetry["contactForce"],
        "external_ft_active": telemetry["externalFTActive"],
        "dynamics_coupling_active": telemetry["dynamicsCouplingActive"],
        "dynamics_hook_status": telemetry["dynamicsHookStatus"],
        "stop_cause": telemetry["stopCause"],
        "mujoco_tracking_error": telemetry["mujocoTrackingError"],
        "loop_hz": telemetry["loopHz"],
    }


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            event = runtime.next_event()
            if event:
                await websocket.send_json({"type": "event", "message": event})
            await websocket.send_json({"type": "telemetry", "data": runtime.snapshot()})
            try:
                # Publish close to the browser's render cadence. Three.js then
                # interpolates between samples without touching the 500 Hz loop.
                message = await asyncio.wait_for(websocket.receive_json(), timeout=1 / 60)
                runtime.command(message)
            except TimeoutError:
                pass
    except WebSocketDisconnect:
        return
