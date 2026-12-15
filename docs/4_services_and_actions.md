# 4. Writing services

In Lesson 1 you called a service from the command line. Now you will run a service server and a client written in Python, and see when to use a service, a topic or an action.

!!! info "Before you start"
    Finish [Lesson 3](3_create_package_pubsub.md). You need **2 terminals**.

## Step 1: The service type

A service type has two parts, split by `---`: the request and the response. We use `AddTwoInts` from the `example_interfaces` package:

```bash
ros2 interface show example_interfaces/srv/AddTwoInts
```

```text title="Expected output"
int64 a
int64 b
---
int64 sum
```

## Step 2: The server

```python title="examples/my_first_pkg/my_first_pkg/add_two_ints_server.py"
--8<-- "examples/my_first_pkg/my_first_pkg/add_two_ints_server.py"
```

`create_service` takes the type, the service name, and a function. ROS 2 calls that function with the request and an empty response, and the function fills in the response and returns it.

**Terminal 1:**

```bash
ros2 run my_first_pkg add_two_ints_server
```

```text title="Expected output"
[INFO] [...] [add_two_ints_server]: Service /add_two_ints is ready.
```

## Step 3: Call it from the command line

**Terminal 2:**

```bash
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 10, b: 32}"
```

```text title="Expected output (last line)"
example_interfaces.srv.AddTwoInts_Response(sum=42)
```

## Step 4: The client

```python title="examples/my_first_pkg/my_first_pkg/add_two_ints_client.py"
--8<-- "examples/my_first_pkg/my_first_pkg/add_two_ints_client.py"
```

How it works:

1. `create_client` makes a client for the service.
2. `wait_for_service` waits until a server is running. Without this, a request sent too early is lost.
3. `call_async` sends the request and returns a **future**, a placeholder for the answer.
4. `spin_until_future_complete` lets ROS 2 do its work until the answer arrives.

**Terminal 2:**

```bash
ros2 run my_first_pkg add_two_ints_client 2 3
```

```text title="Expected output"
[INFO] [...] [add_two_ints_client]: 2 + 3 = 5
```

Stop the server with ++ctrl+c++ and run the client again. It waits and prints `Waiting for /add_two_ints ...` until you start the server.

## Topic, service or action?

| Use a... | When | Example |
|----------|------|---------|
| **Topic** | Data flows all the time, and nobody needs to reply | Camera images, robot position |
| **Service** | You ask once and the answer comes back quickly | "Save the map", "What is the battery level?" |
| **Action** | The job takes seconds or minutes, you want progress, and you may want to cancel | "Drive to the door", "Rotate to 90 degrees" |

You already used an action from the command line in [Lesson 1](1_nodes_topics_services.md#step-5-actions). Nav2 in [Lesson 9](9_navigation_nav2.md) is controlled with an action too. To write your own action server and client, follow the official [action tutorial for Python](https://docs.ros.org/en/lyrical/ROS-Framework/interfaces/actions/Working-with-actions/Writing-an-Action-Server-Client/Py.html).

## Recap

- A service has a request and a response, split by `---` in its type.
- The server gives a function to `create_service`. The client uses `create_client`, `wait_for_service` and `call_async`.
- Use topics for streams, services for quick questions, and actions for long jobs.

## Try it yourself

1. Add a `multiply` service to the server, using the same `AddTwoInts` type.
2. Make the client call the service three times in a row with different numbers.

**Next:** [Lesson 5: TF2 and RViz](5_tf2_and_rviz2.md)
