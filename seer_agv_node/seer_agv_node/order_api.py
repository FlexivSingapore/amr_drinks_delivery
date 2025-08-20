from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
import asyncio
import asyncpg
from pydantic import BaseModel
from db_orders import SessionLocal, add_order, init_db, get_all_orders, get_all_slots
from sqlalchemy.exc import SQLAlchemyError, OperationalError
from fastapi.middleware.cors import CORSMiddleware
import logging
import os

# RUN WITH : uvicorn order_api:app --host 0.0.0.0 --port 8000 --reload

app = FastAPI()

# running the old way
DATABASE_URL = "postgresql://orders_user:database@localhost:5432/orders_db"

# for regular dockerizing
#DATABASE_URL = os.getenv("DATABASE_URL", "postgresql://orders_user:database@db:5432/orders_db")

# this is to be explicit for ecs
#DATABASE_URL = os.getenv("DATABASE_URL", "postgresql://postgres:cjr7$8a4jdWOrcpBZo43iPhp!<dQ@my-database.ctyiywi8mxff.ap-southeast-1.rds.amazonaws.com:5432/postgres")

@app.get("/health")
def health_check():
    return {"status": "ok"}

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],  # Or ["http://localhost:3000"] for more security
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Store connected WebSocket clients
class ConnectionManager:
    def __init__(self):
        self.active_connections: list[WebSocket] = []

    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        self.active_connections.append(websocket)

    def disconnect(self, websocket: WebSocket):
        self.active_connections.remove(websocket)

    async def broadcast(self, message: str):
        for connection in self.active_connections:
            try:
                await connection.send_text(message)
            except RuntimeError:
                # Ignore broken connections
                pass

manager = ConnectionManager()

@app.websocket("/ws/orders")
async def websocket_endpoint(websocket: WebSocket):
    await manager.connect(websocket)
    try:
        while True:
            await websocket.receive_text()  # Keep connection alive
    except WebSocketDisconnect:
        manager.disconnect(websocket)

async def listen_notifications():
    conn = await asyncpg.connect(DATABASE_URL)
    await conn.add_listener("orders_channel", notification_handler)
    try:
        while True:
            await asyncio.sleep(3600)  # Keep alive, real work done in handler
    finally:
        await conn.close()

async def notification_handler(connection, pid, channel, payload):
    # When notification received, broadcast to all WebSocket clients
    await manager.broadcast(payload)

async def wait_for_db(retries=10, delay=3):
    for i in range(retries):
        try:
            init_db()
            print("✅ Database connection established.")
            return
        except OperationalError as e:
            print(f"❌ OperationalError: {str(e.orig)}")
        except SQLAlchemyError as e:
            print(f"❌ SQLAlchemyError: {str(e)}")
        except Exception as e:
            print(f"❌ Unknown error while connecting to DB: {str(e)}")
        
        print(f"⏳ Retrying DB connection in {delay} seconds... (attempt {i+1}/{retries})")
        await asyncio.sleep(delay)
    
    raise Exception("❗ Could not connect to the database after multiple retries.")


@app.on_event("startup")
async def startup_event():
    # Run listen_notifications in background
    await wait_for_db()
    asyncio.create_task(listen_notifications())

# Input model for order creation
class OrderRequest(BaseModel):
    destination: str
    items: list[str] 

@app.post("/orders/")
def create_order(order: OrderRequest):
    session = SessionLocal()
    try:
        # Store the destination exactly as received
        new_order = add_order(session, destination=order.destination, items=order.items)

        return {
            "id": new_order.id,
            "destination": new_order.destination,  # store readable name directly
            "items": order.items,
            "status": new_order.status,
            "timestamp": new_order.timestamp
        }
    except SQLAlchemyError as e:
        session.rollback()
        logging.error(f"Database error: {e}")
        raise HTTPException(status_code=500, detail="Database error")
    finally:
        session.close()

@app.get("/orders/")
def list_orders():
    session = SessionLocal()
    try:
        orders = get_all_orders(session)
        return orders
    finally:
        session.close()

@app.get("/slots/")
def list_slots():
    session = SessionLocal()
    try:
        return get_all_slots(session)
    finally:
        session.close()

