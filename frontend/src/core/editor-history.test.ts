import { DefaultLinkModel, DiagramModel, NodeModel } from '@projectstorm/react-diagrams';
import Editor from './editor';
import { InputBlockModel } from '../components/blocks/basic/input/input-model';
import { OutputBlockModel } from '../components/blocks/basic/output/output-model';
import { PackageBlockModel } from '../components/blocks/package/package-model';

/**
 * Integration tests of undo / redo on the real Editor and diagram engine (no rendering).
 * Most of them check that after undo / redo the editor keeps working on the model that is
 * on screen, with nodes, ports and links that are connected to each other.
 */

const editor = Editor.getInstance();
const model = (): DiagramModel => editor.engine.getModel();
// Links are attached to their ports asynchronously during deserialisation.
const flush = () => new Promise((resolve) => setTimeout(resolve, 0));

const addInput = (name = 'in') => {
    const node = new InputBlockModel({ name });
    node.setPosition(100, 100);
    model().addNode(node);
    return node;
};

const addOutput = (name = 'out') => {
    const node = new OutputBlockModel({ name });
    node.setPosition(400, 100);
    model().addNode(node);
    return node;
};

const connect = (input: InputBlockModel, output: OutputBlockModel) => {
    const link = new DefaultLinkModel();
    link.setSourcePort(input.getPort());
    link.setTargetPort(output.getPort());
    model().addLink(link);
    return link;
};

const nodeIds = () => model().getNodes().map((n) => n.getID()).sort();

beforeEach(async () => {
    editor.clearProject();
    await flush();
});

describe('Editor undo / redo', () => {

    test('nothing to undo on a new project', () => {
        expect(editor.canUndo()).toBe(false);
        expect(editor.canRedo()).toBe(false);
        expect(editor.undo()).toBe(false);
        expect(editor.redo()).toBe(false);
    });

    test('selection, zoom and pan are not undo steps', () => {
        const input = addInput();
        expect(editor.checkpoint()).toBe(true);
        input.setSelected(true);
        model().setZoomLevel(150);
        model().setOffset(20, 30);
        expect(editor.checkpoint()).toBe(false);
    });

    test('undo / redo adding a block', () => {
        const input = addInput();
        editor.checkpoint();

        expect(editor.undo()).toBe(true);
        expect(model().getNodes()).toHaveLength(0);
        expect(editor.canRedo()).toBe(true);

        expect(editor.redo()).toBe(true);
        expect(nodeIds()).toEqual([input.getID()]);
        expect(editor.canRedo()).toBe(false);
    });

    test('undo / redo moving a block', () => {
        const input = addInput();
        editor.checkpoint();
        input.setPosition(250, 300);
        editor.checkpoint();

        editor.undo();
        const restored = model().getNode(input.getID())!;
        expect(restored.getX()).toBe(100);
        expect(restored.getY()).toBe(100);

        editor.redo();
        const redone = model().getNode(input.getID())!;
        expect(redone.getX()).toBe(250);
        expect(redone.getY()).toBe(300);
    });

    test('undo / redo creating and deleting a link', async () => {
        const input = addInput();
        const output = addOutput();
        editor.checkpoint();
        const link = connect(input, output);
        editor.checkpoint();
        link.remove();
        editor.checkpoint();

        editor.undo();
        await flush();
        expect(model().getLinks()).toHaveLength(1);

        editor.undo();
        await flush();
        expect(model().getLinks()).toHaveLength(0);

        editor.redo();
        await flush();
        expect(model().getLinks()).toHaveLength(1);
    });

    test('a new change after undo clears redo', () => {
        addInput();
        editor.checkpoint();
        editor.undo();
        addOutput();
        editor.checkpoint();
        expect(editor.canRedo()).toBe(false);
    });

    test('pending changes are recorded before undo', () => {
        addInput();
        editor.checkpoint();
        addOutput(); // not recorded yet, like a value typed in a block
        editor.undo();
        expect(model().getNodes()).toHaveLength(1);
        editor.redo();
        expect(model().getNodes()).toHaveLength(2);
    });

    /*
     * Regression tests for "blocks stop responding after undo / redo".
     */

    test('engine model and editor model stay the same object after undo / redo', () => {
        addInput();
        editor.checkpoint();
        addOutput();
        editor.checkpoint();
        const before = model();

        editor.undo();
        expect(model()).not.toBe(before);
        // serialise() works on the editor's own model, it must be the one on screen.
        expect(editor.serialise().editor.id).toBe(model().getID());
        const added = addOutput('after-undo');
        const serialisedIds = Object.keys(editor.serialise().editor.layers[1].models);
        expect(serialisedIds).toContain(added.getID());
    });

    test('restored blocks are new objects, not the ones that were removed', () => {
        const input = addInput();
        editor.checkpoint();
        input.setPosition(10, 10);
        editor.checkpoint();

        editor.undo();
        const restored = model().getNode(input.getID());
        expect(restored).toBeDefined();
        expect(restored).not.toBe(input);
        expect(restored!.getParent()).toBe(model().getActiveNodeLayer());
    });

    test('links are attached to the restored ports', async () => {
        const input = addInput();
        const output = addOutput();
        connect(input, output);
        editor.checkpoint();
        output.setPosition(500, 500);
        editor.checkpoint();

        editor.undo();
        await flush();

        const link = model().getLinks()[0];
        const restoredInput = model().getNode(input.getID()) as InputBlockModel;
        const restoredOutput = model().getNode(output.getID()) as OutputBlockModel;
        expect(link.getSourcePort()).toBe(restoredInput.getPort());
        expect(link.getTargetPort()).toBe(restoredOutput.getPort());
        expect(Object.values(restoredInput.getPort().getLinks())).toContain(link);
        expect(Object.values(restoredOutput.getPort().getLinks())).toContain(link);
    });

    test('blocks can be deleted after undo, and that delete is undoable', async () => {
        addInput();
        editor.checkpoint();
        addOutput();
        editor.checkpoint();
        editor.undo();
        await flush();

        const node = model().getNodes()[0] as NodeModel;
        editor.removeNode(node);
        expect(model().getNodes()).toHaveLength(0);

        editor.undo();
        expect(model().getNodes()).toHaveLength(1);
    });

    test('many undo / redo cycles keep the circuit consistent', async () => {
        const input = addInput();
        const output = addOutput();
        editor.checkpoint();
        connect(input, output);
        editor.checkpoint();

        for (let i = 0; i < 5; i++) {
            editor.undo();
            editor.redo();
        }
        await flush();

        expect(nodeIds()).toEqual([input.getID(), output.getID()].sort());
        expect(model().getLinks()).toHaveLength(1);
        // No extra steps were created by the cycles themselves.
        expect(editor.checkpoint()).toBe(false);
    });

    test('zoom, offset and lock state are kept on undo', () => {
        addInput();
        editor.checkpoint();
        model().setZoomLevel(170);
        model().setOffset(-40, 25);

        editor.undo();
        expect(model().getZoomLevel()).toBe(170);
        expect(model().getOffsetX()).toBe(-40);
        expect(model().getOffsetY()).toBe(25);
        expect(model().isLocked()).toBe(false);
    });

    test('undo is disabled while the circuit is locked', () => {
        addInput();
        editor.checkpoint();
        editor.setLock(true);
        expect(editor.canUndo()).toBe(false);
        expect(editor.undo()).toBe(false);
        expect(model().getNodes()).toHaveLength(1);
        editor.setLock(false);
        expect(editor.canUndo()).toBe(true);
    });

    test('opening a new file clears the history', () => {
        addInput();
        editor.checkpoint();
        editor.clearProject();
        expect(editor.canUndo()).toBe(false);
    });

    test('listeners are told about model replacement and history changes', () => {
        const onModel = jest.fn();
        const onHistory = jest.fn();
        const stopModel = editor.onModelReplaced(onModel);
        const stopHistory = editor.onHistoryChange(onHistory);

        addInput();
        editor.checkpoint();
        expect(onHistory).toHaveBeenLastCalledWith({ canUndo: true, canRedo: false });

        editor.undo();
        expect(onModel).toHaveBeenCalledTimes(1);
        expect(onHistory).toHaveBeenLastCalledWith({ canUndo: false, canRedo: true });

        stopModel();
        stopHistory();
        editor.redo();
        expect(onModel).toHaveBeenCalledTimes(1);
    });

    test('a package block has its own history, its changes are one step of the parent', async () => {
        // Make a small project and add it as a package block.
        addInput('pkg-in');
        const project = JSON.parse(JSON.stringify(editor.serialise()));
        editor.clearProject();
        editor.addAsBlock(project, 'pkg');
        expect(editor.canUndo()).toBe(true);

        const pkg = model().getNodes()[0] as PackageBlockModel;
        editor.openPackage(pkg);
        // Inside the block: locked by default, separate (empty) history.
        expect(editor.canUndo()).toBe(false);
        editor.setLock(false);
        expect(editor.canUndo()).toBe(false);

        addOutput('pkg-out');
        editor.checkpoint();
        expect(editor.canUndo()).toBe(true);

        editor.goToPreviousModel();
        const innerNodeCount = (block: PackageBlockModel) => {
            const layer = block.model.layers.find((l: any) => l.type === 'diagram-nodes');
            return Object.keys(layer.models).length;
        };
        expect(innerNodeCount(model().getNodes()[0] as PackageBlockModel)).toBe(2);

        // Undo in the parent reverts the edit made inside the block.
        editor.undo();
        await flush();
        expect(innerNodeCount(model().getNodes()[0] as PackageBlockModel)).toBe(1);
        // And the next undo removes the block itself.
        editor.undo();
        expect(model().getNodes()).toHaveLength(0);
    });
});
