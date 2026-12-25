// Runs the planner off the main thread, so the page never freezes.
import { plan, dockWorld, standardTrain, uniformTrain, cornerWorld, narrowestCorner } from './towtrain.js';

self.onmessage = ({ data }) => {
  const t = performance.now();
  if (data.job === 'dock') {
    const train = standardTrain(3);
    const result = plan(train, dockWorld(train));
    self.postMessage({ job: 'dock', ...result, ms: performance.now() - t });
    return;
  }
  // data = { job: 'fit', count, width, trailer, hitch, todo: [counts to measure] }
  const train = uniformTrain(data.count, data.trailer, data.hitch);
  const result = plan(train, cornerWorld(train, data.width));
  self.postMessage({ job: 'route', ...result, ms: performance.now() - t });
  // One more trailer never needs less room, so start just below the last answer.
  let low = 1;
  for (const count of data.todo) {
    const width = narrowestCorner(uniformTrain(count, data.trailer, data.hitch), low);
    if (width !== null) low = Math.max(1, width - 0.1);
    self.postMessage({ job: 'narrowest', count, width });
  }
  self.postMessage({ job: 'done' });
};
