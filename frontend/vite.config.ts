import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";
const target = process.env.RADARSENSE_BACKEND || "http://127.0.0.1:8100";
export default defineConfig({
  plugins: [react()],
  server: {
    port: 5174,
    proxy: {
      "/api": { target, changeOrigin: true, timeout: 0 },
      "/ws": { target, ws: true, changeOrigin: true, rewriteWsOrigin: true },
    },
  },
});
