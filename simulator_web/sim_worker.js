// sim_worker.js — runs the physics (sim_host.js + sim_engine.js) off the page's main thread.
import { createHost } from './sim_host.js';

const host = createHost((msg, transfer) => postMessage(msg, transfer || []));
onmessage = (ev) => host.handle(ev.data);
