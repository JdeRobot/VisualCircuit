import Fab from '@material-ui/core/Fab';
import ArrowBackIcon from '@material-ui/icons/ArrowBack';
import LockIcon from '@material-ui/icons/Lock';
import LockOpenIcon from '@material-ui/icons/LockOpen';
import {
    CanvasWidget
} from '@projectstorm/react-canvas-core';
import React, { useEffect, useState } from 'react';
import CanvasContainer from '../../components/canvas/canvas-container';
import Editor from '../../core/editor';
import { useHistoryShortcuts } from '../../core/history-shortcuts';
import { useGlobalState } from '../../core/store';
import './styles.scss';


interface BoardProps {
    editor: Editor;
}


/**
 * Board component containing editor canvas.
 * @param props 
 */
function Board(props: BoardProps) {

    const { editor } = props;
    const { state } = useGlobalState();
    // Changes every time the editor shows another model object (undo, redo, open file...).
    const [canvasKey, setCanvasKey] = useState(0);

    useEffect(() => {
        return editor.onModelReplaced(() => setCanvasKey((key) => key + 1));
    }, [editor]);

    useHistoryShortcuts(editor);

    return <div id='board'>
        {state.showingPackage && <Toolbar editor={editor} />}
        <CanvasContainer>
            {/* The key mounts the canvas again for a new model. Block widgets keep local state
                (code, values, ports) taken from their node, reusing them for the new node objects
                with the same ids would leave them pointing to the old, removed nodes. */}
            <CanvasWidget key={canvasKey} engine={editor.engine} className='canvas' />
        </CanvasContainer>
    </div>
}

/**
 * Transparent toolbar with only Lock and Go Back buttons visible.
 * @param props {editor: Editor} 
 */
const Toolbar: React.FC<{ editor: Editor }> = (props) => {

    const { state, setState } = useGlobalState();

    const setLock = (lock: boolean) => {
        // Lock the editor to prevent any modifications
        props.editor.setLock(lock);
        setState({ ...state, locked: lock });
    }

    const goBack = () => {
        // Go up one level in the stack (to previous circuit model)
        props.editor.goToPreviousModel()
        // Set whether it is still showing a package block
        setState({...state, showingPackage: props.editor.showingPackage(), locked: false});
    }

    return (
        <div id='toolbar'>
            <Fab
                variant="extended"
                size='small'
                className='toolbar-button'
                onClick={() => goBack()}>
                <ArrowBackIcon />
                Back
            </Fab>
            <div className='flex-spacer'></div>
            {state.locked &&
                <Fab
                    size='small'
                    className='toolbar-button'
                    onClick={() => setLock(false)}>
                    <LockIcon />
                </Fab>
            }

            {!state.locked &&
                <Fab
                    size='small'
                    className='toolbar-button'
                    onClick={() => setLock(true)}>
                    <LockOpenIcon />
                </Fab>
            }

        </div>
    );
}

export default Board;