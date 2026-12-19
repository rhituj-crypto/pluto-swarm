import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { fileURLToPath } from 'node:url';

// The Pluto meshes are imported straight from the ROS package (src/swarm_v4/models),
// so the dashboard never keeps a second copy of the model.
const repoRoot = fileURLToPath(new URL('..', import.meta.url));
const adapter = process.env.DASHBOARD_ADAPTER ?? 'http://127.0.0.1:8765';
// Mission Setup, hardware Live Demo, Previous Flights: the READ-ONLY hardware adapter (run_hw_adapter.py).
const hwAdapter = process.env.DASHBOARD_HW_ADAPTER ?? 'http://127.0.0.1:8766';

export default defineConfig({
  plugins: [react()],
  assetsInclude: ['**/*.dae'],
  server: {
    host: '127.0.0.1',
    port: 5173,
    fs: { allow: [repoRoot] },
    // Simulation tab: REST + WebSocket of the dashboard adapter (dashboard/adapter/run_adapter.py).
    // Override with DASHBOARD_ADAPTER=http://host:port when it runs elsewhere.
    proxy: {
      '/api': { target: adapter },
      '/ws': { target: adapter, ws: true },
      '/hw': { target: hwAdapter, ws: true },
    },
  },
  build: {
    chunkSizeWarningLimit: 1600,
  },
});
