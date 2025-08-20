// RUN WITH : npm start -- --host 192.168.79.30 --port 3000     in agv-order-ui/src

import React, { useEffect, useState } from "react";

const API_BASE = "http://192.168.79.30:8000";

function App() {
  const [destination, setDestination] = useState("");
  const [item, setItem] = useState("");
  const [message, setMessage] = useState("");
  const [orders, setOrders] = useState([]);
  const [slots, setSlots] = useState({});
  const [loading, setLoading] = useState(false);
  const [showConfirm, setShowConfirm] = useState(false);

  const drinkOptions = [
    "Please select",
    "100 Plus",
    "Sprite",
    "Ice Mountain Water",
    "Ayataka Green Tea",
    "Coca Cola",
    "Ice Lemon Tea",
  ];

  const destinations = ["Please select", "Mun Seng's Desk", "Conference Room", "Guillaume's Desk"];

  const isSubmitDisabled =
    loading ||
    destination === "" ||
    destination === "Please select" ||
    item === "" ||
    item === "Please select";

  const fetchOrders = async () => {
    try {
      const response = await fetch(`${API_BASE}/orders/`);
      if (response.ok) {
        const data = await response.json();
        setOrders(data);
      } else {
        console.error("Failed to fetch orders");
      }
    } catch (error) {
      console.error("Error fetching orders:", error);
    }
  };

  const fetchSlots = async () => {
    try {
      const response = await fetch(`${API_BASE}/slots/`);
      if (response.ok) {
        const data = await response.json();
        setSlots(data);
      } else {
        console.error("Failed to fetch slots");
      }
    } catch (error) {
      console.error("Error fetching slots:", error);
    }
  };

  const submitOrder = async () => {
    setLoading(true);
    setMessage("");
    setShowConfirm(false);

    const data = { destination, items: [item] };

    try {
      const response = await fetch(`${API_BASE}/orders/`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(data),
      });

      if (response.ok) {
        await response.json();
        setMessage(`Order created!`);
        setDestination("");
        setItem("");
        fetchOrders();
      } else {
        setMessage("Error submitting order.");
      }
    } catch (err) {
      console.error(err);
      setMessage("Server not reachable.");
    } finally {
      setLoading(false);
    }
  };

  const handleSubmit = (e) => {
    e.preventDefault();
    if (isSubmitDisabled) return;
    setShowConfirm(true);
  };

  useEffect(() => {
    fetchOrders();
    fetchSlots();

    const ws = new WebSocket(`ws://192.168.79.30:8000/ws/orders`);

    ws.onopen = () => console.log("WebSocket connected");
    ws.onmessage = () => {
      fetchOrders();
      fetchSlots();
    };
    ws.onclose = () => console.log("WebSocket closed");
    ws.onerror = (err) => console.error("WebSocket error", err);

    return () => {
      ws.close();
    };
  }, []);

  useEffect(() => {
    if (message) {
      const timeout = setTimeout(() => setMessage(""), 4000);
      return () => clearTimeout(timeout);
    }
  }, [message]);

  return (
    <div style={{ padding: "2rem", fontFamily: "sans-serif", maxWidth: "600px", margin: "0 auto" }}>
      <h1 style={{ textAlign: "center" }}>AMR Drink Order</h1>

      <form onSubmit={handleSubmit} style={{ display: "flex", flexDirection: "column", gap: "1rem" }}>
        <div>
          <label style={{ fontWeight: "bold" }}>Destination:</label>
          <select value={destination} onChange={(e) => setDestination(e.target.value)} style={{ width: "100%", padding: "0.75rem", fontSize: "1.0rem" }}>
            {destinations.map((dest) => (
              <option key={dest} value={dest}>{dest}</option>
            ))}
          </select>
        </div>

        <div>
          <label style={{ fontWeight: "bold" }}>Drink:</label>
          <select value={item} onChange={(e) => setItem(e.target.value)} style={{ width: "100%", padding: "0.75rem", fontSize: "1.0rem" }}>
            {drinkOptions.map((drink) => (
              <option key={drink} value={drink}>{drink}</option>
            ))}
          </select>
        </div>

        <button
          type="submit"
          disabled={isSubmitDisabled}
          style={{ padding: "0.75rem", fontSize: "1.0rem", backgroundColor: isSubmitDisabled ? "#999" : "#007bff", color: "white", border: "none", cursor: isSubmitDisabled ? "not-allowed" : "pointer" }}
        >
          {loading ? "Submitting..." : "Submit Order"}
        </button>
      </form>

      <div style={{ height: "1.5rem", marginTop: "1rem" }}>{message && <p style={{ color: "green" }}>{message}</p>}</div>

      <h2 style={{ marginTop: "2rem" }}>All Orders</h2>
      <div style={{ overflowX: "auto" }}>
        <table border="1" cellPadding="8" style={{ width: "100%", borderCollapse: "collapse", textAlign: "center" }}>
          <thead>
            <tr>
              <th>ID</th>
              <th>Destination</th>
              <th>Item</th>
              <th>Status</th>
              <th>Timestamp</th>
            </tr>
          </thead>
          <tbody>
            {orders.length === 0 ? (
              <tr>
                <td colSpan="5">No orders yet.</td>
              </tr>
            ) : (
              orders
                .slice()
                .sort((a, b) => new Date(b.timestamp) - new Date(a.timestamp))
                .map((order) => (
                  <tr key={order.id}>
                    <td>{order.id}</td>
                    <td>{order.destination}</td>
                    <td>{order.items.join(", ")}</td>
                    <td style={{ fontWeight: "bold", color: order.status === "pending" ? "orange" : order.status === "delivering" ? "blue" : order.status === "failed" ? "red" : "green" }}>{order.status}</td>
                    <td>{new Date(order.timestamp).toLocaleString()}</td>
                  </tr>
                ))
            )}
          </tbody>
        </table>
      </div>

      <h2 style={{ marginTop: "2rem" }}>Slot Content</h2>
      <div style={{ overflowX: "auto" }}>
        <table border="1" cellPadding="8" style={{ width: "100%", borderCollapse: "collapse", textAlign: "center" }}>
          <thead>
            <tr>
              <th>Slot ID</th>
              <th>Order ID</th>
              <th>Item</th>
              <th>Destination</th>
            </tr>
          </thead>
          <tbody>
            {Object.keys(slots).length === 0 ? (
              <tr>
                <td colSpan="4">No slot data.</td>
              </tr>
            ) : (
              Object.entries(slots).map(([slotId, slot]) => (
                <tr key={slotId}>
                  <td>{slotId}</td>
                  <td>{slot.order_id ?? "-"}</td>
                  <td>{slot.item || "-"}</td>
                  <td>{slot.destination || "-"}</td>
                </tr>
              ))
            )}
          </tbody>
        </table>
      </div>

      {showConfirm && (
        <div style={{ position: "fixed", top: 0, left: 0, width: "100vw", height: "100vh", backgroundColor: "rgba(0,0,0,0.5)", display: "flex", justifyContent: "center", alignItems: "center" }}>
          <div style={{ backgroundColor: "white", padding: "2rem", borderRadius: "8px", maxWidth: "400px", width: "90%", textAlign: "center" }}>
            <p style={{ fontSize: "1.2rem", marginBottom: "1.5rem" }}>Are you sure you want to submit this order?</p>
            <button
              onClick={submitOrder}
              style={{ padding: "0.5rem 1.5rem", marginRight: "1rem", backgroundColor: "#28a745", color: "white", border: "none", borderRadius: "5px" }}
            >
              Confirm
            </button>
            <button
              onClick={() => setShowConfirm(false)}
              style={{ padding: "0.5rem 1.5rem", backgroundColor: "#dc3545", color: "white", border: "none", borderRadius: "5px" }}
            >
              Cancel
            </button>
          </div>
        </div>
      )}
    </div>
  );
}

export default App;