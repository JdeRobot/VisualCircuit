import { DefaultLinkModel, DiagramModel } from '@projectstorm/react-diagrams';
import Editor from './editor';
import { createSnapshot, DEFAULT_HISTORY_LIMIT } from './history';
import { CodeBlockModel } from '../components/blocks/basic/code/code-model';

/**
 * Performance benchmark of undo / redo (model level, no React rendering).
 *
 * Skipped by default so CI timings never make it fail. Run it with:
 *   PERF=1 npm test -- --watchAll=false --testPathPattern=history-perf
 *
 * What is measured, for circuits of different sizes:
 * - checkpoint (no change): cost paid on every mouse up on the page
 * - checkpoint (change):    cost of recording one undo step
 * - undo / redo:            serialise + deserialise of a whole new model (canvas remount not included)
 * - snapshot size:          memory of one history step
 * - full history:           memory when DEFAULT_HISTORY_LIMIT steps are stored
 */

const runPerf = process.env.PERF ? describe : describe.skip;

const editor = Editor.getInstance();
const model = (): DiagramModel => editor.engine.getModel();
const flush = () => new Promise((resolve) => setTimeout(resolve, 0));

const CODE = `def main(inputs, outputs, parameters, synchronise):
    while True:
        frame = inputs.read_image("in")
        if frame is None:
            continue
        outputs.share_image("out", frame)
        synchronise()`;

/**
 * Build a chain of code blocks: block[i].out -> block[i + 1].in
 */
const buildCircuit = (blocks: number) => {
    const nodes: CodeBlockModel[] = [];
    for (let i = 0; i < blocks; i++) {
        const node = new CodeBlockModel({ inputs: ['in'], outputs: ['out'], params: ['p'] });
        node.data.code = CODE;
        node.setPosition((i % 10) * 350, Math.floor(i / 10) * 350);
        model().addNode(node);
        nodes.push(node);
    }
    for (let i = 0; i < blocks - 1; i++) {
        const link = new DefaultLinkModel();
        link.setSourcePort(nodes[i].getPort('out')!);
        link.setTargetPort(nodes[i + 1].getPort('in')!);
        model().addLink(link);
    }
    return nodes;
};

/** Average time of fn in ms over runs. */
const time = (runs: number, fn: (i: number) => void): number => {
    const start = performance.now();
    for (let i = 0; i < runs; i++) {
        fn(i);
    }
    return (performance.now() - start) / runs;
};

const mb = (bytes: number) => bytes / (1024 * 1024);

/**
 * Budgets per circuit size. Typical VisualCircuit circuits have 5 - 50 blocks.
 * 16 ms = one frame at 60 fps, the user cannot notice anything below it.
 */
const BUDGETS: { blocks: number, checkpointMs: number, undoMs: number, historyMb: number }[] = [
    { blocks: 10, checkpointMs: 16, undoMs: 50, historyMb: 10 },
    { blocks: 50, checkpointMs: 16, undoMs: 100, historyMb: 50 },
    { blocks: 200, checkpointMs: 50, undoMs: 300, historyMb: 200 },
];

const results: any[] = [];

runPerf('undo / redo performance', () => {

    beforeEach(async () => {
        editor.clearProject();
        await flush();
    });

    afterAll(() => {
        // eslint-disable-next-line no-console
        console.table(results);
    });

    BUDGETS.forEach(({ blocks, checkpointMs, undoMs, historyMb }) => {
        test(`${blocks} blocks`, async () => {
            const nodes = buildCircuit(blocks);
            editor.checkpoint();

            // Warm up the JIT so the first measured run is not an outlier.
            for (let i = 0; i < 5; i++) {
                editor.checkpoint();
            }

            const checkpointNoChange = time(50, () => editor.checkpoint());

            const checkpointChange = time(50, (i) => {
                nodes[0].setPosition(i * 2, i * 2);
                editor.checkpoint();
            });

            // Undo and redo between recorded steps.
            const undo = time(20, () => editor.undo());
            const redo = time(20, () => editor.redo());
            await flush();

            // Circuit still intact after all of that.
            expect(model().getNodes()).toHaveLength(blocks);
            expect(model().getLinks()).toHaveLength(blocks - 1);

            // Memory: strings are UTF-16, 2 bytes per character.
            const snapshot = createSnapshot(model().serialize(), { name: '', version: '', description: '', author: '', image: '' });
            const snapshotBytes = (snapshot.json.length + snapshot.key.length) * 2;
            const fullHistoryMb = mb(snapshotBytes * DEFAULT_HISTORY_LIMIT);

            results.push({
                blocks,
                'checkpoint no change (ms)': +checkpointNoChange.toFixed(2),
                'checkpoint change (ms)': +checkpointChange.toFixed(2),
                'undo (ms)': +undo.toFixed(2),
                'redo (ms)': +redo.toFixed(2),
                'snapshot (KB)': +(snapshotBytes / 1024).toFixed(1),
                [`history x${DEFAULT_HISTORY_LIMIT} (MB)`]: +fullHistoryMb.toFixed(2),
            });

            expect(checkpointNoChange).toBeLessThan(checkpointMs);
            expect(checkpointChange).toBeLessThan(checkpointMs);
            expect(undo).toBeLessThan(undoMs);
            expect(redo).toBeLessThan(undoMs);
            expect(fullHistoryMb).toBeLessThan(historyMb);
        });
    });
});

// Keeps Jest from reporting "Your test suite must contain at least one test" when skipped.
test.skip('history performance (set PERF=1 to run)', () => {});
