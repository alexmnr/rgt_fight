import type { Metadata } from "../src/model";
export const metadata: Metadata = {
  robots: ["ur20", "nex10"].map((name) => ({ name,
    joints: Array.from({ length: 6 }, (_, i) => ({ name: `${name}_j${i}`, lower: -7, upper: 7, initial: 0 })) })),
  scene: { package: "rgt_manager", config: "config.yaml", urdf: "rgt.xacro",
    config_sha256: "config", urdf_sha256: "urdf", attachments: { lightsaber_blue: "nex10", lightsaber_red: "ur20" } },
};
