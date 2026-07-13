# LASER TCP Tunnel

ROS 2 Humble package to share ROS topics with a wireless network using TCP protocol

## About the Package
The nodes contained here are responsible for:

*   **Establishing a high-performance TCP tunnel** between two ROS 2 environments (typically an onboard companion computer and a ground station).
*   **Dynamically discovering and subscribing to ROS 2 topics** on the sender side (`tcp_bridge`), optimizing network load by using generic subscribers and serialization.
*   **Reducing serialization/deserialization overhead** and eliminating constant memory allocation/deallocation (`malloc`/`free` jitter) by reusing binary buffers and utilizing ROS 2 Serialized Messages directly.
*   **Enforcing efficient data transmission** through scatter-gather I/O (`writev`/`sendmsg`), zero-delay socket configurations (`TCP_NODELAY`), and an adaptive ZSTD compression layer for larger payloads.
*   **Recreating matching publishers on the receiver side** (`tcp_receive`) while dynamically reconstructing original Quality of Service (QoS) profiles (Reliability, Durability, and Depth).

---

## Provided Nodes
Below is a list of the main ROS 2 nodes provided by this package.

### 1. tcp_bridge
**Description:** This node acts as a TCP server that dynamically captures local ROS 2 topics and forwards them through a raw network socket. It automatically extracts original topic definitions, types, and QoS settings, assigning a lightweight numeric ID to each topic stream to avoid sending heavy string headers on every payload packet.

**Subscribed Topics:**
*   **Dynamic/Generic:** Subscribes dynamically to **all active topics** detected in the ROS 2 graph (except system topics like `/rosout` or `/parameter_events`) if `discover_all` is enabled, or to a custom list specified in `topic_names`.

**Configurable Parameters:**
Depending on your needs, you can configure the bridge to either discover all topics automatically or monitor a specific list.

If discover_all inside bridge_params.yaml is true, the setup automatically streams every active ROS 2 topic found in the local graph.

```yaml
tcp_bridge:
  ros__parameters:
    tcp_port: 5000
    discover_all: true
```
Otherwise, with discover_all false, the setup will stream the topics listed inside bridge_topics.yaml.

```yaml
tcp_bridge:
  ros__parameters:
    topic_names: 
      - /uav1/px4_api/odometry
      - /uav1/fast_lio/laser_map
      - /tf
      - /tf_static
```

### 2. tcp_receive

**Description:** This node acts as a TCP client that connects to the tcp_bridge. It processes the incoming binary stream, handles network disconnection/reconnection sequences gracefully, and unpackages the numeric topic IDs back into formal ROS 2 structures. Upon receiving a new registration header, it dynamically creates a matching Generic Publisher with appropriate QoS configurations to mirror the remote telemetry.

**Published Topics:**

*    **Dynamic/Generic:** Re-publishes all received network messages back into the local ROS 2 network using their original names and message definitions.

**Configurable Parameters:**
This file configures the client node on the receiving end to establish the connection back to the bridge's host machine.

```yaml
tcp_receive:
  ros__parameters:
    tcp_ip: "192.168.0.98"
    tcp_port: 5000
```


### **Note:** 
Ensure that the tcp_port matches on both the bridge and receiver configuration files, and that the tcp_ip points exactly to the machine running the tcp_bridge.
