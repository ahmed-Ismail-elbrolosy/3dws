/******/ (() => { // webpackBootstrap
/******/ 	"use strict";
/******/ 	// The require scope
/******/ 	var __webpack_require__ = {};
/******/ 	
/************************************************************************/
/******/ 	/* webpack/runtime/define property getters */
/******/ 	(() => {
/******/ 		// define getter functions for harmony exports
/******/ 		__webpack_require__.d = (exports, definition) => {
/******/ 			for(var key in definition) {
/******/ 				if(__webpack_require__.o(definition, key) && !__webpack_require__.o(exports, key)) {
/******/ 					Object.defineProperty(exports, key, { enumerable: true, get: definition[key] });
/******/ 				}
/******/ 			}
/******/ 		};
/******/ 	})();
/******/ 	
/******/ 	/* webpack/runtime/hasOwnProperty shorthand */
/******/ 	(() => {
/******/ 		__webpack_require__.o = (obj, prop) => (Object.prototype.hasOwnProperty.call(obj, prop))
/******/ 	})();
/******/ 	
/******/ 	/* webpack/runtime/make namespace object */
/******/ 	(() => {
/******/ 		// define __esModule on exports
/******/ 		__webpack_require__.r = (exports) => {
/******/ 			if(typeof Symbol !== 'undefined' && Symbol.toStringTag) {
/******/ 				Object.defineProperty(exports, Symbol.toStringTag, { value: 'Module' });
/******/ 			}
/******/ 			Object.defineProperty(exports, '__esModule', { value: true });
/******/ 		};
/******/ 	})();
/******/ 	
/************************************************************************/
var __webpack_exports__ = {};
/*!**********************!*\
  !*** ./src/index.ts ***!
  \**********************/
__webpack_require__.r(__webpack_exports__);
/* harmony export */ __webpack_require__.d(__webpack_exports__, {
/* harmony export */   activate: () => (/* binding */ activate)
/* harmony export */ });
function activate(extensionContext) {
    extensionContext.registerPanel({
        name: "ROV Stereo Control",
        initPanel: initControlPanel,
    });
}
function initControlPanel(context) {
    const container = context.panelElement;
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
                    if (exportEl)
                        exportEl.textContent = result.file_path;
                }
            }
            catch (e) {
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
    context.onRender = (renderState, done) => {
        if (renderState.currentFrame) {
            for (const msg of renderState.currentFrame) {
                if (msg.topic === "/rov/stereo/status") {
                    const data = msg.message;
                    const stateEl = document.getElementById("rov-state");
                    const fpsEl = document.getElementById("rov-fps");
                    const pointsEl = document.getElementById("rov-points");
                    const imuEl = document.getElementById("rov-imu");
                    if (stateEl)
                        stateEl.textContent = data.state || "idle";
                    if (fpsEl)
                        fpsEl.textContent = (data.fps ?? 0).toFixed(1);
                    if (pointsEl)
                        pointsEl.textContent = (data.map_point_count ?? 0).toLocaleString();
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

module.exports = __webpack_exports__;
/******/ })()
;
//# sourceMappingURL=data:application/json;charset=utf-8;base64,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TSxLQUFLLEdBQUcsUUFBUSxDQUFDLGNBQWMsQ0FBQyxTQUFTLENBQUMsQ0FBQztvQkFFakQsSUFBSSxPQUFPO3dCQUFFLE9BQU8sQ0FBQyxXQUFXLEdBQUcsSUFBSSxDQUFDLEtBQUssSUFBSSxNQUFNLENBQUM7b0JBQ3hELElBQUksS0FBSzt3QkFBRSxLQUFLLENBQUMsV0FBVyxHQUFHLENBQUMsSUFBSSxDQUFDLEdBQUcsSUFBSSxDQUFDLENBQUMsQ0FBQyxPQUFPLENBQUMsQ0FBQyxDQUFDLENBQUM7b0JBQzFELElBQUksUUFBUTt3QkFBRSxRQUFRLENBQUMsV0FBVyxHQUFHLENBQUMsSUFBSSxDQUFDLGVBQWUsSUFBSSxDQUFDLENBQUMsQ0FBQyxjQUFjLEVBQUUsQ0FBQztvQkFDbEYsSUFBSSxLQUFLLEVBQUUsQ0FBQzt3QkFDVixLQUFLLENBQUMsV0FBVyxHQUFHLElBQUksQ0FBQyxRQUFRLElBQUksS0FBSyxDQUFDO3dCQUMzQyxLQUFLLENBQUMsS0FBSyxDQUFDLEtBQUssR0FBRyxJQUFJLENBQUMsVUFBVSxDQUFDLENBQUMsQ0FBQyxTQUFTLENBQUMsQ0FBQyxDQUFDLE1BQU0sQ0FBQztvQkFDM0QsQ0FBQztnQkFDSCxDQUFDO1lBQ0gsQ0FBQztRQUNILENBQUM7UUFDRCxJQUFJLEVBQUUsQ0FBQztJQUNULENBQUMsQ0FBQztJQUVGLHVDQUF1QztJQUN2QyxPQUFPLENBQUMsS0FBSyxDQUFDLEVBQUUsTUFBTSxFQUFFLENBQUMsb0JBQW9CLENBQUMsRUFBRSxDQUFDLENBQUM7QUFDcEQsQ0FBQyIsInNvdXJjZXMiOlsid2VicGFjazovL3Jvdi1zdGVyZW8tY29udHJvbC1wYW5lbC93ZWJwYWNrL2Jvb3RzdHJhcCIsIndlYnBhY2s6Ly9yb3Ytc3RlcmVvLWNvbnRyb2wtcGFuZWwvd2VicGFjay9ydW50aW1lL2RlZmluZSBwcm9wZXJ0eSBnZXR0ZXJzIiwid2VicGFjazovL3Jvdi1zdGVyZW8tY29udHJvbC1wYW5lbC93ZWJwYWNrL3J1bnRpbWUvaGFzT3duUHJvcGVydHkgc2hvcnRoYW5kIiwid2VicGFjazovL3Jvdi1zdGVyZW8tY29udHJvbC1wYW5lbC93ZWJwYWNrL3J1bnRpbWUvbWFrZSBuYW1lc3BhY2Ugb2JqZWN0Iiwid2VicGFjazovL3Jvdi1zdGVyZW8tY29udHJvbC1wYW5lbC8uL3NyYy9pbmRleC50cyJdLCJzb3VyY2VzQ29udGVudCI6WyIvLyBUaGUgcmVxdWlyZSBzY29wZVxudmFyIF9fd2VicGFja19yZXF1aXJlX18gPSB7fTtcblxuIiwiLy8gZGVmaW5lIGdldHRlciBmdW5jdGlvbnMgZm9yIGhhcm1vbnkgZXhwb3J0c1xuX193ZWJwYWNrX3JlcXVpcmVfXy5kID0gKGV4cG9ydHMsIGRlZmluaXRpb24pID0+IHtcblx0Zm9yKHZhciBrZXkgaW4gZGVmaW5pdGlvbikge1xuXHRcdGlmKF9fd2VicGFja19yZXF1aXJlX18ubyhkZWZpbml0aW9uLCBrZXkpICYmICFfX3dlYnBhY2tfcmVxdWlyZV9fLm8oZXhwb3J0cywga2V5KSkge1xuXHRcdFx0T2JqZWN0LmRlZmluZVByb3BlcnR5KGV4cG9ydHMsIGtleSwgeyBlbnVtZXJhYmxlOiB0cnVlLCBnZXQ6IGRlZmluaXRpb25ba2V5XSB9KTtcblx0XHR9XG5cdH1cbn07IiwiX193ZWJwYWNrX3JlcXVpcmVfXy5vID0gKG9iaiwgcHJvcCkgPT4gKE9iamVjdC5wcm90b3R5cGUuaGFzT3duUHJvcGVydHkuY2FsbChvYmosIHByb3ApKSIsIi8vIGRlZmluZSBfX2VzTW9kdWxlIG9uIGV4cG9ydHNcbl9fd2VicGFja19yZXF1aXJlX18uciA9IChleHBvcnRzKSA9PiB7XG5cdGlmKHR5cGVvZiBTeW1ib2wgIT09ICd1bmRlZmluZWQnICYmIFN5bWJvbC50b1N0cmluZ1RhZykge1xuXHRcdE9iamVjdC5kZWZpbmVQcm9wZXJ0eShleHBvcnRzLCBTeW1ib2wudG9TdHJpbmdUYWcsIHsgdmFsdWU6ICdNb2R1bGUnIH0pO1xuXHR9XG5cdE9iamVjdC5kZWZpbmVQcm9wZXJ0eShleHBvcnRzLCAnX19lc01vZHVsZScsIHsgdmFsdWU6IHRydWUgfSk7XG59OyIsImltcG9ydCB7IEV4dGVuc2lvbkNvbnRleHQgfSBmcm9tIFwiQGZveGdsb3ZlL2V4dGVuc2lvblwiO1xuXG5leHBvcnQgZnVuY3Rpb24gYWN0aXZhdGUoZXh0ZW5zaW9uQ29udGV4dDogRXh0ZW5zaW9uQ29udGV4dCk6IHZvaWQge1xuICBleHRlbnNpb25Db250ZXh0LnJlZ2lzdGVyUGFuZWwoe1xuICAgIG5hbWU6IFwiUk9WIFN0ZXJlbyBDb250cm9sXCIsXG4gICAgaW5pdFBhbmVsOiBpbml0Q29udHJvbFBhbmVsLFxuICB9KTtcbn1cblxuZnVuY3Rpb24gaW5pdENvbnRyb2xQYW5lbChjb250ZXh0OiBhbnkpOiB2b2lkIHtcbiAgY29uc3QgY29udGFpbmVyID0gY29udGV4dC5wYW5lbEVsZW1lbnQgYXMgSFRNTERpdkVsZW1lbnQ7XG4gIGNvbnRhaW5lci5zdHlsZS5jc3NUZXh0ID0gYFxuICAgIGZvbnQtZmFtaWx5OiAtYXBwbGUtc3lzdGVtLCBCbGlua01hY1N5c3RlbUZvbnQsICdTZWdvZSBVSScsIHNhbnMtc2VyaWY7XG4gICAgcGFkZGluZzogMTZweDsgY29sb3I6ICNlMGUwZTA7IGJhY2tncm91bmQ6ICMxZTFlMmU7XG4gICAgZGlzcGxheTogZmxleDsgZmxleC1kaXJlY3Rpb246IGNvbHVtbjsgZ2FwOiAxMnB4O1xuICBgO1xuXG4gIC8vIFN0YXR1cyBzZWN0aW9uXG4gIGNvbnN0IHN0YXR1c0RpdiA9IGRvY3VtZW50LmNyZWF0ZUVsZW1lbnQoXCJkaXZcIik7XG4gIHN0YXR1c0Rpdi5zdHlsZS5jc3NUZXh0ID0gYFxuICAgIGRpc3BsYXk6IGdyaWQ7IGdyaWQtdGVtcGxhdGUtY29sdW1uczogMWZyIDFmciAxZnI7IGdhcDogOHB4O1xuICAgIHBhZGRpbmc6IDEycHg7IGJhY2tncm91bmQ6ICMyYTJhM2U7IGJvcmRlci1yYWRpdXM6IDhweDtcbiAgYDtcbiAgc3RhdHVzRGl2LmlubmVySFRNTCA9IGBcbiAgICA8ZGl2PjxzbWFsbCBzdHlsZT1cImNvbG9yOiM4ODhcIj5TdGF0dXM8L3NtYWxsPjxkaXYgaWQ9XCJyb3Ytc3RhdGVcIj5pZGxlPC9kaXY+PC9kaXY+XG4gICAgPGRpdj48c21hbGwgc3R5bGU9XCJjb2xvcjojODg4XCI+RlBTPC9zbWFsbD48ZGl2IGlkPVwicm92LWZwc1wiPjAuMDwvZGl2PjwvZGl2PlxuICAgIDxkaXY+PHNtYWxsIHN0eWxlPVwiY29sb3I6Izg4OFwiPk1hcCBQb2ludHM8L3NtYWxsPjxkaXYgaWQ9XCJyb3YtcG9pbnRzXCI+MDwvZGl2PjwvZGl2PlxuICAgIDxkaXY+PHNtYWxsIHN0eWxlPVwiY29sb3I6Izg4OFwiPklNVSBNb2RlPC9zbWFsbD48ZGl2IGlkPVwicm92LWltdVwiPm9mZjwvZGl2PjwvZGl2PlxuICAgIDxkaXY+PHNtYWxsIHN0eWxlPVwiY29sb3I6Izg4OFwiPkxhc3QgRXhwb3J0PC9zbWFsbD48ZGl2IGlkPVwicm92LWV4cG9ydFwiIHN0eWxlPVwiZm9udC1zaXplOjExcHg7d29yZC1icmVhazpicmVhay1hbGxcIj4tPC9kaXY+PC9kaXY+XG4gIGA7XG4gIGNvbnRhaW5lci5hcHBlbmRDaGlsZChzdGF0dXNEaXYpO1xuXG4gIC8vIEJ1dHRvbnMgc2VjdGlvblxuICBjb25zdCBidG5TdHlsZSA9IGBcbiAgICBwYWRkaW5nOiAxMHB4IDE2cHg7IGJvcmRlcjogbm9uZTsgYm9yZGVyLXJhZGl1czogNnB4O1xuICAgIGZvbnQtc2l6ZTogMTRweDsgZm9udC13ZWlnaHQ6IDYwMDsgY3Vyc29yOiBwb2ludGVyO1xuICAgIHRyYW5zaXRpb246IG9wYWNpdHkgMC4ycztcbiAgYDtcblxuICBjb25zdCBidXR0b25Db25maWdzID0gW1xuICAgIHsgbGFiZWw6IFwiRXhwb3J0IENsb3VkIChQTFkpXCIsIHNlcnZpY2U6IFwiL3Jvdi9zdGVyZW8vcG9zdHByb2MvZXhwb3J0X2Nsb3VkXCIsXG4gICAgICB0eXBlOiBcInJvdl9zdGVyZW9faW50ZXJmYWNlcy9zcnYvRXhwb3J0Q2xvdWRcIixcbiAgICAgIHJlcXVlc3Q6IHsgb3V0cHV0X3BhdGg6IFwiXCIsIGZvcm1hdDogXCJwbHlcIiB9LFxuICAgICAgY29sb3I6IFwiIzRmYzNmN1wiIH0sXG4gICAgeyBsYWJlbDogXCJFeHBvcnQgTWVzaCAoUExZKVwiLCBzZXJ2aWNlOiBcIi9yb3Yvc3RlcmVvL3Bvc3Rwcm9jL2V4cG9ydF9tZXNoXCIsXG4gICAgICB0eXBlOiBcInJvdl9zdGVyZW9faW50ZXJmYWNlcy9zcnYvRXhwb3J0TWVzaFwiLFxuICAgICAgcmVxdWVzdDogeyBvdXRwdXRfcGF0aDogXCJcIiwgZm9ybWF0OiBcInBseVwiLCB2b3hlbF9zaXplOiAwLjAgfSxcbiAgICAgIGNvbG9yOiBcIiM4MWM3ODRcIiB9LFxuICAgIHsgbGFiZWw6IFwiT3BlbiBNZXNoIFZpZXdlclwiLCBzZXJ2aWNlOiBcIi9yb3Yvc3RlcmVvL3Bvc3Rwcm9jL29wZW5fdmlld2VyXCIsXG4gICAgICB0eXBlOiBcInJvdl9zdGVyZW9faW50ZXJmYWNlcy9zcnYvT3BlblZpZXdlclwiLFxuICAgICAgcmVxdWVzdDogeyBmaWxlX3BhdGg6IFwiXCIgfSxcbiAgICAgIGNvbG9yOiBcIiNmZmI3NGRcIiB9LFxuICBdO1xuXG4gIGNvbnN0IGJ0bkRpdiA9IGRvY3VtZW50LmNyZWF0ZUVsZW1lbnQoXCJkaXZcIik7XG4gIGJ0bkRpdi5zdHlsZS5jc3NUZXh0ID0gXCJkaXNwbGF5OiBmbGV4OyBnYXA6IDhweDsgZmxleC13cmFwOiB3cmFwO1wiO1xuXG4gIGZvciAoY29uc3QgY2ZnIG9mIGJ1dHRvbkNvbmZpZ3MpIHtcbiAgICBjb25zdCBidG4gPSBkb2N1bWVudC5jcmVhdGVFbGVtZW50KFwiYnV0dG9uXCIpO1xuICAgIGJ0bi50ZXh0Q29udGVudCA9IGNmZy5sYWJlbDtcbiAgICBidG4uc3R5bGUuY3NzVGV4dCA9IGJ0blN0eWxlICsgYGJhY2tncm91bmQ6ICR7Y2ZnLmNvbG9yfTsgY29sb3I6ICMwMDA7YDtcbiAgICBidG4ub25tb3VzZWVudGVyID0gKCkgPT4geyBidG4uc3R5bGUub3BhY2l0eSA9IFwiMC44XCI7IH07XG4gICAgYnRuLm9ubW91c2VsZWF2ZSA9ICgpID0+IHsgYnRuLnN0eWxlLm9wYWNpdHkgPSBcIjFcIjsgfTtcbiAgICBidG4ub25jbGljayA9IGFzeW5jICgpID0+IHtcbiAgICAgIGJ0bi5kaXNhYmxlZCA9IHRydWU7XG4gICAgICBidG4udGV4dENvbnRlbnQgPSBcIldvcmtpbmcuLi5cIjtcbiAgICAgIHRyeSB7XG4gICAgICAgIGNvbnN0IHJlc3VsdCA9IGF3YWl0IGNvbnRleHQuY2FsbFNlcnZpY2UoY2ZnLnNlcnZpY2UsIGNmZy5yZXF1ZXN0KTtcbiAgICAgICAgYnRuLnRleHRDb250ZW50ID0gcmVzdWx0Py5zdWNjZXNzID8gXCJEb25lIVwiIDogXCJGYWlsZWRcIjtcbiAgICAgICAgaWYgKHJlc3VsdD8uZmlsZV9wYXRoKSB7XG4gICAgICAgICAgY29uc3QgZXhwb3J0RWwgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZChcInJvdi1leHBvcnRcIik7XG4gICAgICAgICAgaWYgKGV4cG9ydEVsKSBleHBvcnRFbC50ZXh0Q29udGVudCA9IHJlc3VsdC5maWxlX3BhdGg7XG4gICAgICAgIH1cbiAgICAgIH0gY2F0Y2ggKGU6IGFueSkge1xuICAgICAgICBidG4udGV4dENvbnRlbnQgPSBcIkVycm9yXCI7XG4gICAgICAgIGNvbnNvbGUuZXJyb3IoYFNlcnZpY2UgY2FsbCBmYWlsZWQ6ICR7ZS5tZXNzYWdlfWApO1xuICAgICAgfVxuICAgICAgc2V0VGltZW91dCgoKSA9PiB7IGJ0bi50ZXh0Q29udGVudCA9IGNmZy5sYWJlbDsgYnRuLmRpc2FibGVkID0gZmFsc2U7IH0sIDIwMDApO1xuICAgIH07XG4gICAgYnRuRGl2LmFwcGVuZENoaWxkKGJ0bik7XG4gIH1cblxuICAvLyBEaXJlY3QgXCJPcGVuIFdlYiBWaWV3ZXJcIiBidXR0b24g4oCUIG9wZW5zIHRocmVlLmpzIHZpZXdlciBpbiBicm93c2VyIHRhYlxuICBjb25zdCB3ZWJCdG4gPSBkb2N1bWVudC5jcmVhdGVFbGVtZW50KFwiYnV0dG9uXCIpO1xuICB3ZWJCdG4udGV4dENvbnRlbnQgPSBcIk9wZW4gV2ViIFZpZXdlclwiO1xuICB3ZWJCdG4uc3R5bGUuY3NzVGV4dCA9IGJ0blN0eWxlICsgXCJiYWNrZ3JvdW5kOiAjY2U5M2Q4OyBjb2xvcjogIzAwMDtcIjtcbiAgd2ViQnRuLm9ubW91c2VlbnRlciA9ICgpID0+IHsgd2ViQnRuLnN0eWxlLm9wYWNpdHkgPSBcIjAuOFwiOyB9O1xuICB3ZWJCdG4ub25tb3VzZWxlYXZlID0gKCkgPT4geyB3ZWJCdG4uc3R5bGUub3BhY2l0eSA9IFwiMVwiOyB9O1xuICB3ZWJCdG4ub25jbGljayA9ICgpID0+IHsgd2luZG93Lm9wZW4oXCJodHRwOi8vbG9jYWxob3N0OjgwODBcIiwgXCJfYmxhbmtcIik7IH07XG4gIGJ0bkRpdi5hcHBlbmRDaGlsZCh3ZWJCdG4pO1xuXG4gIGNvbnRhaW5lci5hcHBlbmRDaGlsZChidG5EaXYpO1xuXG4gIC8vIFN1YnNjcmliZSB0byBzdGF0dXMgdG9waWNcbiAgY29udGV4dC5zdWJzY3JpYmUoeyB0b3BpY3M6IFtcIi9yb3Yvc3RlcmVvL3N0YXR1c1wiXSB9KTtcbiAgY29udGV4dC5vblJlbmRlciA9IChyZW5kZXJTdGF0ZTogYW55LCBkb25lOiAoKSA9PiB2b2lkKSA9PiB7XG4gICAgaWYgKHJlbmRlclN0YXRlLmN1cnJlbnRGcmFtZSkge1xuICAgICAgZm9yIChjb25zdCBtc2cgb2YgcmVuZGVyU3RhdGUuY3VycmVudEZyYW1lKSB7XG4gICAgICAgIGlmIChtc2cudG9waWMgPT09IFwiL3Jvdi9zdGVyZW8vc3RhdHVzXCIpIHtcbiAgICAgICAgICBjb25zdCBkYXRhID0gbXNnLm1lc3NhZ2UgYXMgYW55O1xuICAgICAgICAgIGNvbnN0IHN0YXRlRWwgPSBkb2N1bWVudC5nZXRFbGVtZW50QnlJZChcInJvdi1zdGF0ZVwiKTtcbiAgICAgICAgICBjb25zdCBmcHNFbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKFwicm92LWZwc1wiKTtcbiAgICAgICAgICBjb25zdCBwb2ludHNFbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKFwicm92LXBvaW50c1wiKTtcbiAgICAgICAgICBjb25zdCBpbXVFbCA9IGRvY3VtZW50LmdldEVsZW1lbnRCeUlkKFwicm92LWltdVwiKTtcblxuICAgICAgICAgIGlmIChzdGF0ZUVsKSBzdGF0ZUVsLnRleHRDb250ZW50ID0gZGF0YS5zdGF0ZSB8fCBcImlkbGVcIjtcbiAgICAgICAgICBpZiAoZnBzRWwpIGZwc0VsLnRleHRDb250ZW50ID0gKGRhdGEuZnBzID8/IDApLnRvRml4ZWQoMSk7XG4gICAgICAgICAgaWYgKHBvaW50c0VsKSBwb2ludHNFbC50ZXh0Q29udGVudCA9IChkYXRhLm1hcF9wb2ludF9jb3VudCA/PyAwKS50b0xvY2FsZVN0cmluZygpO1xuICAgICAgICAgIGlmIChpbXVFbCkge1xuICAgICAgICAgICAgaW11RWwudGV4dENvbnRlbnQgPSBkYXRhLmltdV9tb2RlIHx8IFwib2ZmXCI7XG4gICAgICAgICAgICBpbXVFbC5zdHlsZS5jb2xvciA9IGRhdGEuaW11X2FjdGl2ZSA/IFwiIzgxYzc4NFwiIDogXCIjODg4XCI7XG4gICAgICAgICAgfVxuICAgICAgICB9XG4gICAgICB9XG4gICAgfVxuICAgIGRvbmUoKTtcbiAgfTtcblxuICAvLyBSZXF1ZXN0IG1lc3NhZ2UgZnJhbWVzIGZvciBvdXIgdG9waWNcbiAgY29udGV4dC53YXRjaCh7IHRvcGljczogW1wiL3Jvdi9zdGVyZW8vc3RhdHVzXCJdIH0pO1xufVxuIl0sIm5hbWVzIjpbXSwic291cmNlUm9vdCI6IiJ9