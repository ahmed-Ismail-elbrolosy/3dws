import { ExtensionContext } from "@foxglove/extension";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({
    name: "ROV Stereo Control",
    initPanel: initControlPanel,
  });
}

function initControlPanel(context: any): void {
  const container = context.panelElement as HTMLDivElement;
  container.style.cssText = `
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    padding: 16px; color: #e0e0e0; background: #1e1e2e;
    display: flex; flex-direction: column; gap: 12px;
  `;

  // Status section
  const statusDiv = document.createElement("div");
  statusDiv.style.cssText = `
    display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px;
    padding: 12px; background: #2a2a3e; border-radius: 8px;
  `;
  statusDiv.innerHTML = `
    <div><small style="color:#888">Status</small><div id="rov-state">idle</div></div>
    <div><small style="color:#888">FPS</small><div id="rov-fps">0.0</div></div>
    <div><small style="color:#888">Map Points</small><div id="rov-points">0</div></div>
    <div><small style="color:#888">IMU Mode</small><div id="rov-imu">off</div></div>
    <div><small style="color:#888">Last Export</small><div id="rov-export" style="font-size:11px;word-break:break-all">-</div></div>
  `;
  container.appendChild(statusDiv);

  // Buttons section
  const btnStyle = `
    padding: 10px 16px; border: none; border-radius: 6px;
    font-size: 14px; font-weight: 600; cursor: pointer;
    transition: opacity 0.2s;
  `;

  const buttonConfigs = [
    { label: "Export Cloud (PLY)", service: "/rov/stereo/postproc/export_cloud",
      type: "rov_stereo_interfaces/srv/ExportCloud",
      request: { output_path: "", format: "ply" },
      color: "#4fc3f7" },
    { label: "Export Mesh (PLY)", service: "/rov/stereo/postproc/export_mesh",
      type: "rov_stereo_interfaces/srv/ExportMesh",
      request: { output_path: "", format: "ply", voxel_size: 0.0 },
      color: "#81c784" },
    { label: "Open Mesh Viewer", service: "/rov/stereo/postproc/open_viewer",
      type: "rov_stereo_interfaces/srv/OpenViewer",
      request: { file_path: "" },
      color: "#ffb74d" },
  ];

  const btnDiv = document.createElement("div");
  btnDiv.style.cssText = "display: flex; gap: 8px; flex-wrap: wrap;";

  for (const cfg of buttonConfigs) {
    const btn = document.createElement("button");
    btn.textContent = cfg.label;
    btn.style.cssText = btnStyle + `background: ${cfg.color}; color: #000;`;
    btn.onmouseenter = () => { btn.style.opacity = "0.8"; };
    btn.onmouseleave = () => { btn.style.opacity = "1"; };
    btn.onclick = async () => {
      btn.disabled = true;
      btn.textContent = "Working...";
      try {
        const result = await context.callService(cfg.service, cfg.request);
        btn.textContent = result?.success ? "Done!" : "Failed";
        if (result?.file_path) {
          const exportEl = document.getElementById("rov-export");
          if (exportEl) exportEl.textContent = result.file_path;
        }
      } catch (e: any) {
        btn.textContent = "Error";
        console.error(`Service call failed: ${e.message}`);
      }
      setTimeout(() => { btn.textContent = cfg.label; btn.disabled = false; }, 2000);
    };
    btnDiv.appendChild(btn);
  }

  // Direct "Open Web Viewer" button — opens three.js viewer in browser tab
  const webBtn = document.createElement("button");
  webBtn.textContent = "Open Web Viewer";
  webBtn.style.cssText = btnStyle + "background: #ce93d8; color: #000;";
  webBtn.onmouseenter = () => { webBtn.style.opacity = "0.8"; };
  webBtn.onmouseleave = () => { webBtn.style.opacity = "1"; };
  webBtn.onclick = () => { window.open("http://localhost:8080", "_blank"); };
  btnDiv.appendChild(webBtn);

  container.appendChild(btnDiv);

  // Subscribe to status topic
  context.subscribe({ topics: ["/rov/stereo/status"] });
  context.onRender = (renderState: any, done: () => void) => {
    if (renderState.currentFrame) {
      for (const msg of renderState.currentFrame) {
        if (msg.topic === "/rov/stereo/status") {
          const data = msg.message as any;
          const stateEl = document.getElementById("rov-state");
          const fpsEl = document.getElementById("rov-fps");
          const pointsEl = document.getElementById("rov-points");
          const imuEl = document.getElementById("rov-imu");

          if (stateEl) stateEl.textContent = data.state || "idle";
          if (fpsEl) fpsEl.textContent = (data.fps ?? 0).toFixed(1);
          if (pointsEl) pointsEl.textContent = (data.map_point_count ?? 0).toLocaleString();
          if (imuEl) {
            imuEl.textContent = data.imu_mode || "off";
            imuEl.style.color = data.imu_active ? "#81c784" : "#888";
          }
        }
      }
    }
    done();
  };

  // Request message frames for our topic
  context.watch({ topics: ["/rov/stereo/status"] });
}
