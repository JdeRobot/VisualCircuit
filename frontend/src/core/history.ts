import { ProjectInfo } from "./constants";

/**
 * A point-in-time copy of the circuit shown in the editor.
 */
export interface HistorySnapshot {
    /**
     * JSON string of `{ model, info }`, where `model` is the output of `DiagramModel.serialize()`.
     * Kept as a string so that later edits can never mutate a stored snapshot.
     */
    json: string;
    /**
     * Normalised fingerprint of the snapshot, used to decide whether anything meaningful changed.
     * Things that are not user edits (selection, zoom, pan, port coordinates) are left out.
     */
    key: string;
}

export interface HistoryState {
    canUndo: boolean;
    canRedo: boolean;
}

/** Default number of undo steps kept per circuit level. */
export const DEFAULT_HISTORY_LIMIT = 100;

/**
 * Strip everything from a serialised node/link that changes without the user editing the circuit.
 */
const normaliseModel = (model: any) => {
    const { selected, ...rest } = model;
    if (Array.isArray(rest.ports)) {
        // Port coordinates are recalculated by the renderer, they are not user edits.
        rest.ports = rest.ports.map(({ x, y, selected: _s, ...port }: any) => ({
            ...port,
            links: Array.isArray(port.links) ? [...port.links].sort() : port.links
        }));
    }
    if (Array.isArray(rest.points)) {
        // First and last points follow the ports they are attached to.
        // Only the points a user added in between are part of the circuit.
        rest.points = rest.points.slice(1, -1).map(({ selected: _s, ...point }: any) => point);
    }
    if (rest.model && Array.isArray(rest.model.layers)) {
        // Package blocks carry their inner circuit, normalise it the same way.
        rest.model = normaliseLayers(rest.model);
    }
    return rest;
}

/**
 * Normalise the layers of a serialised DiagramModel. Layer ids, zoom, offset and grid are dropped.
 */
const normaliseLayers = (serialisedModel: any): any[] => {
    return (serialisedModel?.layers || []).map((layer: any) => {
        const models = layer.models || {};
        return {
            type: layer.type,
            models: Object.keys(models).sort().map((id) => normaliseModel(models[id]))
        };
    });
}

/**
 * Build the fingerprint of a serialised DiagramModel and the project information.
 * Zoom, offset, grid size, layer ids and selection are ignored.
 * @param serialisedModel Output of `DiagramModel.serialize()`
 * @param info Project information
 */
export const fingerprint = (serialisedModel: any, info: ProjectInfo): string => {
    return JSON.stringify({ layers: normaliseLayers(serialisedModel), info });
}

/**
 * Create a snapshot from a serialised DiagramModel and the project information.
 * @param serialisedModel Output of `DiagramModel.serialize()`
 * @param info Project information
 */
export const createSnapshot = (serialisedModel: any, info: ProjectInfo): HistorySnapshot => {
    return {
        json: JSON.stringify({ model: serialisedModel, info: info }),
        key: fingerprint(serialisedModel, info)
    };
}

/**
 * Snapshot based undo / redo history.
 *
 * `current` always holds the snapshot of what is on screen. Recording a new snapshot moves
 * `current` onto the undo stack. Undo and redo move `current` between the two stacks and return
 * the snapshot that has to be shown.
 */
export class History {

    private undoStack: HistorySnapshot[] = [];
    private redoStack: HistorySnapshot[] = [];
    private current: HistorySnapshot | null = null;
    private pauseCount = 0;
    private readonly limit: number;
    private readonly onChange?: () => void;

    constructor(onChange?: () => void, limit: number = DEFAULT_HISTORY_LIMIT) {
        this.onChange = onChange;
        this.limit = Math.max(1, limit);
    }

    /**
     * Drop all history and start again from the given snapshot.
     */
    public reset(snapshot: HistorySnapshot | null): void {
        this.undoStack = [];
        this.redoStack = [];
        this.current = snapshot;
        this.notify();
    }

    /**
     * Replace the current snapshot without touching the undo / redo stacks.
     * Used after an undo / redo, or after a change that should not be undoable.
     */
    public rebase(snapshot: HistorySnapshot): void {
        this.current = snapshot;
    }

    /**
     * Record the state on screen. Nothing is recorded if it is the same as the current snapshot
     * or if the history is paused.
     * @returns True if a new undo step was added.
     */
    public record(snapshot: HistorySnapshot): boolean {
        if (this.isPaused()) {
            return false;
        }
        if (!this.current) {
            this.current = snapshot;
            return false;
        }
        if (this.current.key === snapshot.key) {
            return false;
        }
        this.undoStack.push(this.current);
        if (this.undoStack.length > this.limit) {
            this.undoStack.shift();
        }
        this.redoStack = [];
        this.current = snapshot;
        this.notify();
        return true;
    }

    /**
     * Step back.
     * @returns Snapshot to be shown, or null if there is nothing to undo.
     */
    public undo(): HistorySnapshot | null {
        if (this.isPaused() || !this.current || this.undoStack.length === 0) {
            return null;
        }
        this.redoStack.push(this.current);
        this.current = this.undoStack.pop()!;
        this.notify();
        return this.current;
    }

    /**
     * Step forward.
     * @returns Snapshot to be shown, or null if there is nothing to redo.
     */
    public redo(): HistorySnapshot | null {
        if (this.isPaused() || !this.current || this.redoStack.length === 0) {
            return null;
        }
        this.undoStack.push(this.current);
        this.current = this.redoStack.pop()!;
        this.notify();
        return this.current;
    }

    public canUndo(): boolean {
        return !this.isPaused() && this.undoStack.length > 0;
    }

    public canRedo(): boolean {
        return !this.isPaused() && this.redoStack.length > 0;
    }

    public getState(): HistoryState {
        return { canUndo: this.canUndo(), canRedo: this.canRedo() };
    }

    public getCurrent(): HistorySnapshot | null {
        return this.current;
    }

    /**
     * Stop recording. Calls can be nested, each pause needs one resume.
     */
    public pause(): void {
        this.pauseCount += 1;
        this.notify();
    }

    public resume(): void {
        this.pauseCount = Math.max(0, this.pauseCount - 1);
        this.notify();
    }

    public isPaused(): boolean {
        return this.pauseCount > 0;
    }

    private notify(): void {
        this.onChange && this.onChange();
    }
}
