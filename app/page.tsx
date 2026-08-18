import type { Metadata } from "next";
import Workbench from "./workbench";

export const metadata: Metadata = {
  title: "UR20 Twin — URSim × MuJoCo",
  description: "A 500 Hz UR20 digital twin driven from URSim with ur_rtde.",
};

export default function Home() {
  return <Workbench />;
}
