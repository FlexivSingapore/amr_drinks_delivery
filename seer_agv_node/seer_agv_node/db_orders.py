from sqlalchemy import create_engine, Column, Integer, String, Text, DateTime, func, text, ForeignKey, text
from sqlalchemy.orm import declarative_base, sessionmaker
from datetime import datetime
import json
import os

# this is for normal use
DATABASE_URL = "postgresql+psycopg2://orders_user:database@localhost:5432/orders_db"
engine = create_engine(DATABASE_URL)

# this is for dockerizing
#raw_db_url = os.getenv("DATABASE_URL", "postgresql://orders_user:database@db:5432/orders_db")
#SQLALCHEMY_DATABASE_URL = raw_db_url.replace("postgresql://", "postgresql+psycopg2://")

# being explicit with ecs
#raw_db_url = os.getenv("DATABASE_URL", "postgresql://postgres:cjr7$8a4jdWOrcpBZo43iPhp!<dQ@my-database.ctyiywi8mxff.ap-southeast-1.rds.amazonaws.com:5432/postgres")
#SQLALCHEMY_DATABASE_URL = raw_db_url.replace("postgresql://", "postgresql+psycopg2://")

# to access database directly use cmd -> psql -U orders_user -d orders_db
# password is "database"

#engine = create_engine(SQLALCHEMY_DATABASE_URL)
SessionLocal = sessionmaker(bind=engine, autoflush=False, autocommit=False)

Base = declarative_base()

class Order(Base):
    __tablename__ = "orders"
    id = Column(Integer, primary_key=True, index=True)
    destination = Column(String, index=True)
    items = Column(Text)  # store JSON string of list here
    status = Column(String, index=True)
    timestamp = Column(DateTime(timezone=True), server_default=func.now())

class SlotContent(Base):
    __tablename__ = "slot_contents"
    slot_id = Column(Integer, primary_key=True, index=True)
    order_id = Column(Integer, ForeignKey("orders.id"), nullable=True)
    item = Column(String)
    destination = Column(String)

def init_db():
    Base.metadata.create_all(bind=engine)

# Helper functions

def add_order(session, destination, items, status="pending", timestamp=None):
    if timestamp is None:
        order = Order(destination=destination, items=json.dumps(items), status=status)
    else:
        order = Order(destination=destination, items=json.dumps(items), status=status, timestamp=timestamp)
    session.add(order)
    session.commit()
    session.refresh(order)

    # Send notification about new order with order id
    session.execute(text(f"NOTIFY orders_channel, 'order_added:{order.id}';"))
    session.commit()

    return order

def get_pending_orders(session):
    results = session.query(Order).filter(Order.status == "pending").all()
    orders = []
    for order in results:
        order_data = {
            "id": order.id,
            "destination": order.destination,
            "items": json.loads(order.items),
            "status": order.status,
            "timestamp": order.timestamp,
        }
        orders.append(order_data)
    return orders

def has_pending_orders(session):
    return session.query(Order).filter(Order.status == "pending").count() > 0

def update_order_status(session, order_id, new_status):
    order = session.query(Order).filter(Order.id == order_id).first()
    if order:
        order.status = new_status
        session.commit()

        # Notify listeners about order update
        session.execute(text(f"NOTIFY orders_channel, 'order_updated:{order.id}';"))
        session.commit()

        return True
    return False

def clear_orders(session):
    session.query(Order).delete()
    session.commit()

def get_all_orders(session):
    results = session.query(Order).all()
    orders = []
    for order in results:
        order_data = {
            "id": order.id,
            "destination": order.destination,
            "items": json.loads(order.items),
            "status": order.status,
            "timestamp": order.timestamp,
        }
        orders.append(order_data)
    return orders


def set_slot_content(session, slot_id: int, order_id: int | None, item: str, destination: str):
    slot = session.query(SlotContent).filter(SlotContent.slot_id == slot_id).first()
    if slot:
        slot.order_id = order_id
        slot.item = item
        slot.destination = destination
    else:
        slot = SlotContent(slot_id=slot_id, order_id=order_id, item=item, destination=destination)
        session.add(slot)
    session.commit()

def clear_slot(session, slot_id: int):
    slot = session.query(SlotContent).filter(SlotContent.slot_id == slot_id).first()
    if slot:
        session.delete(slot)
        session.commit()

def get_slot_content(session, slot_id: int):
    slot = session.query(SlotContent).filter(SlotContent.slot_id == slot_id).first()
    if slot:
        return {
            "slot_id": slot.slot_id,
            "order_id": slot.order_id,
            "item": slot.item,
            "destination": slot.destination
        }
    return None

def get_all_slots(session):
    slots = session.query(SlotContent).order_by(SlotContent.slot_id).all()
    return {
        slot.slot_id: {
            "order_id": slot.order_id,
            "item": slot.item,
            "destination": slot.destination,
        }
        for slot in slots
    }

def has_any_drink_in_slots(session):
    count = session.query(SlotContent).filter(SlotContent.item != None, SlotContent.item != "").count()
    return count > 0

def clear_non_in_progress_orders(session):
    session.query(Order).filter(Order.status != "delivering").delete(synchronize_session=False)
    session.commit()

def reset_db(session):
    """
    Clears all orders and slots and resets primary key sequences.
    """
    # Delete all SlotContent first (depends on orders)
    session.query(SlotContent).delete()
    session.commit()

    # Delete all orders
    session.query(Order).delete()
    session.commit()

    # Reset sequences manually (PostgreSQL-specific)
    session.execute(text("ALTER SEQUENCE orders_id_seq RESTART WITH 1;"))
    session.execute(text("ALTER SEQUENCE slot_contents_slot_id_seq RESTART WITH 1;"))
    session.commit()

if __name__ == "__main__":
    session = SessionLocal()
    try:
        reset_db(session)
        print("✅ Database has been reset.")
    finally:
        session.close()