from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from typing import Dict, Optional
import os
import asyncio

import numpy as np
def convert_numpy(obj):
    if isinstance(obj, dict):
        return {k: convert_numpy(v) for k, v in obj.items()}
    elif isinstance(obj, list):
        return [convert_numpy(v) for v in obj]
    elif isinstance(obj, np.bool_):
        return bool(obj)
    elif isinstance(obj, np.integer):
        return int(obj)
    elif isinstance(obj, np.floating):
        return float(obj)
    elif isinstance(obj, np.ndarray):
        return convert_numpy(obj.tolist())
    return obj

from concurrent.futures import ThreadPoolExecutor

import optimizer

from contextlib import asynccontextmanager

@asynccontextmanager
async def lifespan(app: FastAPI):
    # Load the graph into memory on startup
    loop = asyncio.get_running_loop()
    await loop.run_in_executor(None, optimizer.get_or_load_graph)
    yield

app = FastAPI(title="EV Route Optimizer API", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

class OptimizeRequest(BaseModel):
    origin: str
    destination: str
    model: str
    preference: str
    initial_soc_pct: float = 90.0
    arrival_soc_pct: float = 10.0
    max_detour_km: float = 5.0
    client_id: Optional[str] = None

# Ensure results directory exists and mount it
results_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ev_optimizer_results")
os.makedirs(results_dir, exist_ok=True)
app.mount("/results", StaticFiles(directory=results_dir), name="results")

executor = ThreadPoolExecutor(max_workers=2)

class ConnectionManager:
    def __init__(self):
        self.active_connections: Dict[str, WebSocket] = {}

    async def connect(self, websocket: WebSocket, client_id: str):
        await websocket.accept()
        self.active_connections[client_id] = websocket

    def disconnect(self, websocket: WebSocket, client_id: str):
        if client_id in self.active_connections and self.active_connections[client_id] == websocket:
            del self.active_connections[client_id]

    async def send_message(self, message: str, client_id: str):
        if client_id in self.active_connections:
            try:
                await self.active_connections[client_id].send_text(message)
            except Exception as e:
                print(f"Error sending ws message: {e}")

manager = ConnectionManager()

@app.websocket("/ws/progress/{client_id}")
async def websocket_endpoint(websocket: WebSocket, client_id: str):
    await manager.connect(websocket, client_id)
    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        manager.disconnect(websocket, client_id)

@app.get("/api/models")
def get_models():
    return list(optimizer.VEHICLE_MODELS.keys())

def run_opt_sync(origin, destination, model, preference, initial_soc_pct, arrival_soc_pct, max_detour_km, client_id, main_loop):
    def progress_callback(msg: str):
        if client_id and main_loop:
            asyncio.run_coroutine_threadsafe(manager.send_message(msg, client_id), main_loop)
            
    return optimizer.run_optimization(
        origin, destination, model, preference, 
        initial_soc_pct, arrival_soc_pct, max_detour_km,
        progress_callback=progress_callback
    )

# Simple in-memory cache for optimization results
results_cache = {}


from fastapi.responses import FileResponse

@app.get("/api/download/{filename}")
def download_file(filename: str):
    file_path = os.path.join(results_dir, filename)
    if os.path.exists(file_path):
        return FileResponse(path=file_path, filename=filename, media_type='text/csv', headers={"Content-Disposition": f"attachment; filename={filename}"})
    raise HTTPException(status_code=404, detail="File not found")

@app.post("/api/optimize")

async def optimize_route(req: OptimizeRequest):
    cache_key = f"{req.origin}_{req.destination}_{req.model}_{req.preference}_{req.initial_soc_pct}_{req.arrival_soc_pct}_{req.max_detour_km}"
    
    if cache_key in results_cache:
        print(f"Returning cached result for: {cache_key}")
        if req.client_id:
            await manager.send_message("Found result in cache! Returning immediately...", req.client_id)
        return results_cache[cache_key]
        
    try:
        loop = asyncio.get_running_loop()
        if req.client_id:
            await manager.send_message("Starting route optimization request...", req.client_id)
            
        result = await loop.run_in_executor(
            executor,
            run_opt_sync,
            req.origin, req.destination, req.model, req.preference, req.initial_soc_pct, req.arrival_soc_pct, req.max_detour_km, req.client_id, loop
        )
        
        if result:
            clean_result = convert_numpy(result)
            results_cache[cache_key] = clean_result
            return clean_result
    except Exception as e:
        import traceback
        traceback.print_exc()
        raise HTTPException(status_code=500, detail=str(e))
