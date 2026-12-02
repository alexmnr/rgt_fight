// Explicit live mock test, outside the vitest suite.
// node test/bridge-smoke.mjs ws://localhost:8766
import assert from "node:assert/strict";
import { FoxgloveClient } from "@foxglove/ws-protocol";
import { parse } from "@foxglove/rosmsg";
import { MessageReader, MessageWriter } from "@foxglove/rosmsg2-serialization";
import { WebSocket } from "ws";

const ws = new WebSocket(process.argv[2] ?? "ws://localhost:8765", ["foxglove.sdk.v1", FoxgloveClient.SUPPORTED_SUBPROTOCOL]);
ws.on("unexpected-response", (_request, response) => {
  let body = "";
  response.on("data", (data) => { body += data.toString(); });
  response.on("end", () => { console.error(`WebSocket handshake ${response.statusCode}: ${body}`); process.exit(1); });
});
const client = new FoxgloveClient({ ws });
const services = new Map();
const readers = new Map();
const pending = new Map();
let callId = 0;
let lastStatus;
let stage = "waiting for status/services";
const deadline = setTimeout(() => { console.error(`Bridge smoke test timed out: ${stage}; ready=${lastStatus?.ready}; services=${services.size}`); process.exit(1); }, 20000);
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
const until = async (predicate) => { while (!predicate()) await sleep(10); };
client.on("advertiseServices", (items) => { for (const service of items) services.set(service.name, service); });
client.on("advertise", (channels) => {
  for (const channel of channels) {
    if (channel.topic === "/rgt_choreography/status") {
      readers.set(client.subscribe(channel.id), new MessageReader(parse(channel.schema, { ros2: true })));
    }
  }
});
client.on("message", ({ subscriptionId, data }) => {
  lastStatus = readers.get(subscriptionId)?.readMessage(data) ?? lastStatus;
});
client.on("serviceCallResponse", ({ callId: id, data }) => {
  const waiter = pending.get(id);
  if (waiter) { pending.delete(id); waiter.resolve(waiter.reader.readMessage(data)); }
});
client.on("serviceCallFailure", ({ callId: id, message }) => pending.get(id)?.reject(new Error(message)));
client.on("error", (error) => { console.error(error); process.exit(1); });

async function service(path, request) {
  stage = path;
  const definition = services.get("/rgt_choreography/" + path);
  assert.ok(definition, path);
  const requestSchema = definition.request?.schema ?? definition.requestSchema;
  const responseSchema = definition.response?.schema ?? definition.responseSchema;
  const writer = new MessageWriter(parse(requestSchema, { ros2: true }));
  const reader = new MessageReader(parse(responseSchema, { ros2: true }));
  const id = callId++;
  const response = new Promise((resolve, reject) => pending.set(id, { resolve, reject, reader }));
  client.sendServiceCallRequest({ serviceId: definition.id, callId: id, encoding: "cdr", data: writer.writeMessage(request) });
  const result = await response;
  assert.equal(result.success, true, result.error);
  return result;
}

try {
  await until(() => lastStatus?.ready && services.has("/rgt_choreography/export_animation"));
  const metadata = JSON.parse((await service("get_metadata", { json: "" })).json);
  assert.equal(metadata.robots.length, 2);
  const project = JSON.parse((await service("get_project", { json: "" })).json);
  await service("load_project", { json: JSON.stringify(project) });
  const paused = await service("transport", { command: "pause", value: 0 });
  assert.equal(paused.status.commanded.name.length, 12);
  // Publish a JointState over precisely the CDR client channel used by the panel.
  const schema = `std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\n================================================================================\nMSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n================================================================================\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n`;
  const channel = client.advertise({ topic: "/rgt_choreography/preview", encoding: "cdr",
    schemaName: "sensor_msgs/msg/JointState", schemaEncoding: "ros2msg", schema });
  const writer = new MessageWriter(parse(schema, { ros2: true }));
  const pose = project.keyframes[Math.min(1, project.keyframes.length - 1)].positions;
  const position = Object.values(pose);
  await sleep(400);
  client.sendMessage(channel, writer.writeMessage({ header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
    name: Object.keys(pose), position, velocity: [], effort: [] }));
  stage = "waiting for client preview";
  await until(() => JSON.stringify(Array.from(lastStatus.commanded.position)) === JSON.stringify(position));
  const compiled = JSON.parse((await service("export_animation", { json: "" })).json);
  assert.equal(compiled.format, "rgt-choreography-playback");
  client.unadvertise(channel);
  console.log("PASS: Foxglove Bridge service discovery, CDR status, metadata/load/transport/export and JointState client preview");
} finally {
  clearTimeout(deadline); ws.close();
}
