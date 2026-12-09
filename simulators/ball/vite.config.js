import { defineConfig } from 'vite';

export default defineConfig({
  server: {
    host: true,
    port: 34812,
    strictPort: true,
    allowedHosts: ['panel-ai.u372863.nyat.app', '.nyat.app'],
    hmr: {
      clientPort: 34812,
    },
  },
  preview: {
    host: true,
    port: 34812,
    strictPort: true,
    allowedHosts: ['panel-ai.u372863.nyat.app', '.nyat.app'],
  },
});
