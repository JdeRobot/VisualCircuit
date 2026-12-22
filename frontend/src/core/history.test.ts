import { createSnapshot, fingerprint, History, HistorySnapshot } from './history';
import { ProjectInfo } from './constants';

const info: ProjectInfo = { name: '', version: '', description: '', author: '', image: '' };

/** Snapshot with a given key, content does not matter for the stack logic. */
const snap = (key: string): HistorySnapshot => ({ json: JSON.stringify({ key }), key });

/** Minimal serialised DiagramModel with one node layer. */
const serialisedModel = (nodes: any, extra: any = {}) => ({
    id: 'model',
    offsetX: 0,
    offsetY: 0,
    zoom: 100,
    gridSize: 0,
    layers: [{ id: 'layer-1', type: 'diagram-nodes', models: nodes }],
    ...extra
});

describe('History', () => {

    test('starts empty', () => {
        const history = new History();
        history.reset(snap('a'));
        expect(history.canUndo()).toBe(false);
        expect(history.canRedo()).toBe(false);
        expect(history.undo()).toBeNull();
        expect(history.redo()).toBeNull();
    });

    test('records only real changes', () => {
        const history = new History();
        history.reset(snap('a'));
        expect(history.record(snap('a'))).toBe(false);
        expect(history.canUndo()).toBe(false);
        expect(history.record(snap('b'))).toBe(true);
        expect(history.canUndo()).toBe(true);
    });

    test('undo and redo walk through the steps in order', () => {
        const history = new History();
        history.reset(snap('a'));
        history.record(snap('b'));
        history.record(snap('c'));

        expect(history.undo()!.key).toBe('b');
        expect(history.undo()!.key).toBe('a');
        expect(history.undo()).toBeNull();
        expect(history.getCurrent()!.key).toBe('a');

        expect(history.redo()!.key).toBe('b');
        expect(history.redo()!.key).toBe('c');
        expect(history.redo()).toBeNull();
        expect(history.getCurrent()!.key).toBe('c');
    });

    test('a new change after undo clears redo', () => {
        const history = new History();
        history.reset(snap('a'));
        history.record(snap('b'));
        history.undo();
        expect(history.canRedo()).toBe(true);
        history.record(snap('x'));
        expect(history.canRedo()).toBe(false);
        expect(history.undo()!.key).toBe('a');
    });

    test('keeps at most limit steps', () => {
        const history = new History(undefined, 3);
        history.reset(snap('0'));
        ['1', '2', '3', '4', '5'].forEach((k) => history.record(snap(k)));
        const keys: string[] = [];
        let s;
        while ((s = history.undo())) {
            keys.push(s.key);
        }
        expect(keys).toEqual(['4', '3', '2']);
    });

    test('pause blocks recording, undo and redo until resumed', () => {
        const history = new History();
        history.reset(snap('a'));
        history.record(snap('b'));
        history.pause();
        history.pause();
        expect(history.record(snap('c'))).toBe(false);
        expect(history.canUndo()).toBe(false);
        expect(history.undo()).toBeNull();
        history.resume();
        expect(history.isPaused()).toBe(true);
        history.resume();
        expect(history.isPaused()).toBe(false);
        expect(history.undo()!.key).toBe('a');
    });

    test('rebase replaces the current snapshot without adding a step', () => {
        const history = new History();
        history.reset(snap('a'));
        history.rebase(snap('b'));
        expect(history.canUndo()).toBe(false);
        expect(history.record(snap('b'))).toBe(false);
    });

    test('notifies listeners on changes', () => {
        const onChange = jest.fn();
        const history = new History(onChange);
        history.reset(snap('a'));
        history.record(snap('b'));
        history.undo();
        history.redo();
        expect(onChange).toHaveBeenCalledTimes(4);
        history.record(snap('b'));
        expect(onChange).toHaveBeenCalledTimes(4);
    });
});

describe('fingerprint', () => {

    const node = (extra: any = {}) => ({
        id: 'n1', type: 'basic.input', x: 10, y: 20, selected: false, locked: false,
        data: { name: 'in' },
        ports: [{ id: 'p1', type: 'port.output', name: 'input-out', x: 1, y: 2, selected: false, links: ['l2', 'l1'] }],
        ...extra
    });

    test('ignores selection, zoom, offset and port coordinates', () => {
        const a = fingerprint(serialisedModel({ n1: node() }), info);
        const b = fingerprint(serialisedModel({
            n1: node({
                selected: true,
                ports: [{ id: 'p1', type: 'port.output', name: 'input-out', x: 500, y: 600, selected: true, links: ['l1', 'l2'] }]
            })
        }, { zoom: 150, offsetX: 30, offsetY: 40 }), info);
        expect(a).toBe(b);
    });

    test('detects moved blocks and changed data', () => {
        const base = fingerprint(serialisedModel({ n1: node() }), info);
        expect(fingerprint(serialisedModel({ n1: node({ x: 11 }) }), info)).not.toBe(base);
        expect(fingerprint(serialisedModel({ n1: node({ data: { name: 'other' } }) }), info)).not.toBe(base);
        expect(fingerprint(serialisedModel({ n1: node() }), { ...info, name: 'renamed' })).not.toBe(base);
    });

    test('ignores the end points of links but not the points added in between', () => {
        const link = (points: any[]) => serialisedModel({
            l1: { id: 'l1', type: 'default', selected: false, source: 'n1', target: 'n2', points }
        });
        const p = (id: string, x: number) => ({ id, type: 'point', x, y: 0, selected: false });
        const base = fingerprint(link([p('a', 0), p('b', 100)]), info);
        expect(fingerprint(link([p('a', 5), p('b', 105)]), info)).toBe(base);
        expect(fingerprint(link([p('a', 0), p('m', 50), p('b', 100)]), info)).not.toBe(base);
    });

    test('normalises the inner circuit of package blocks', () => {
        const pkg = (inner: any) => serialisedModel({
            n1: { id: 'n1', type: 'block.package', x: 0, y: 0, ports: [], model: inner }
        });
        const a = fingerprint(pkg(serialisedModel({ n2: node() })), info);
        const b = fingerprint(pkg(serialisedModel({ n2: node({ selected: true }) }, { zoom: 200 })), info);
        const c = fingerprint(pkg(serialisedModel({ n2: node({ x: 99 }) })), info);
        expect(a).toBe(b);
        expect(a).not.toBe(c);
    });

    test('createSnapshot stores a copy that later edits cannot change', () => {
        const model = serialisedModel({ n1: node() });
        const snapshot = createSnapshot(model, info);
        model.layers[0].models.n1.x = 999;
        expect(JSON.parse(snapshot.json).model.layers[0].models.n1.x).toBe(10);
    });
});
