import type { PanelExtensionContext } from "@foxglove/extension";
import { ros2humble } from "@foxglove/rosmsg-msgs-common";
import type { Pose, Project, Metadata, Status } from "./model";

export const PREFIX = "/rgt_choreography/";
export class Connection {
  private advertised = false;
  constructor(readonly context: PanelExtensionContext) {}
  async service<T = unknown>(path: string, request: unknown = {}): Promise<T> {
    if (!this.context.callService) throw new Error("Connect to a live Foxglove Bridge with services enabled");
    const response = await this.context.callService(PREFIX + path, request) as { success: boolean; error: string; json?: string; status?: Status };
    if (!response.success) throw new Error(response.error || "Backend rejected request");
    return (response.json ? JSON.parse(response.json) : response.status) as T;
  }
  metadata(): Promise<Metadata> { return this.service("get_metadata", { json: "" }); }
  project(): Promise<Project> { return this.service("get_project", { json: "" }); }
  load(project: Project): Promise<Project> { return this.service("load_project", { json: JSON.stringify(project) }); }
  transport(command: string, value = 0): Promise<Status> { return this.service("transport", { command, value }); }
  async restorePreview(pose: Pose): Promise<void> {
    // Advertise the latest-value channel early, and acknowledge the initial
    // draft through a service while its new DDS publisher is being discovered.
    this.preview(pose);
    await this.service("preview_pose", { pose: {
      header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
      name: Object.keys(pose), position: Object.values(pose), velocity: [], effort: [],
    } });
  }
  preview(pose: Pose): void {
    if (!this.context.advertise || !this.context.publish) throw new Error("Live topic publishing is unavailable");
    if (!this.advertised) {
      this.context.advertise(PREFIX + "preview", "sensor_msgs/JointState", {
        datatypes: new Map([
          ["builtin_interfaces/Time", ros2humble["builtin_interfaces/Time"]],
          ["std_msgs/Header", ros2humble["std_msgs/Header"]],
          ["sensor_msgs/JointState", ros2humble["sensor_msgs/JointState"]],
        ]),
      });
      this.advertised = true;
    }
    this.context.publish(PREFIX + "preview", {
      header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
      name: Object.keys(pose), position: Object.values(pose), velocity: [], effort: [],
    });
  }
  dispose(): void { if (this.advertised) this.context.unadvertise?.(PREFIX + "preview"); }
}
