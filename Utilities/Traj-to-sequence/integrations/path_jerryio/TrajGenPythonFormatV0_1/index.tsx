import { makeAutoObservable } from "mobx";
import { MainApp, getAppStores } from "@core/MainApp";
import { makeId } from "@core/Util";
import { Quantity } from "@core/Unit";
import { GeneralConfig, convertFormat } from "../Config";
import { Format, importPDJDataFromTextFile } from "../Format";
import { AddCubicSegment, AddLinearSegment, ConvertSegment, InsertControls, InsertPaths } from "@core/Command";
import { PointCalculationResult, getPathPoints } from "@core/Calculation";
import { EndControl, Path, Segment, SegmentVariant } from "@core/Path";
import { UserInterface } from "@core/Layout";
import { PathConfigImpl } from "./PathConfig";
import { GeneralConfigImpl } from "./GeneralConfig";

export class TrajGenPythonFormatV0_1 implements Format {
  isInit: boolean = false;
  uid: string;

  private gc = new GeneralConfigImpl(this);
  private readonly disposers: (() => void)[] = [];

  constructor() {
    this.uid = makeId(10);
    makeAutoObservable(this);
  }

  createNewInstance(): Format {
    return new TrajGenPythonFormatV0_1();
  }

  getName(): string {
    return "TrajGen Python v0.1";
  }

  getDescription(): string {
    return "Exports the waypoints as a Python list.";
  }

  register(app: MainApp, ui: UserInterface): void {
    if (this.isInit) return;
    this.isInit = true;

    this.disposers.push(
      app.history.addEventListener("beforeExecution", event => {
        // Enforce linear path segments because python solver uses straight constraints
        if (event.isCommandInstanceOf(AddCubicSegment)) {
          event.isCancelled = true;
          const cancelledCommand = event.command;
          app.history.execute(
            `Add linear segment with end control point ${cancelledCommand.end.uid} to path ${cancelledCommand.path.uid}`,
            new AddLinearSegment(cancelledCommand.path, cancelledCommand.end)
          );
        } else if (event.isCommandInstanceOf(ConvertSegment) && event.command.variant === SegmentVariant.Cubic) {
          event.isCancelled = true;
        } else if (event.isCommandInstanceOf(InsertPaths)) {
          event.command.inserting.forEach(path => {
            path.segments.forEach(segment => {
              segment.controls = [segment.first, segment.last];
            });
          });
        } else if (event.isCommandInstanceOf(InsertControls)) {
          event.command.inserting = event.command.inserting.filter(control => control instanceof EndControl);
        }
      })
    );
  }

  unregister(): void {
    this.disposers.forEach(disposer => disposer());
  }

  getGeneralConfig(): GeneralConfig { return this.gc; }

  createPath(...segments: Segment[]): Path {
    return new Path(new PathConfigImpl(this), ...segments);
  }

  getPathPoints(path: Path): PointCalculationResult {
    return getPathPoints(path, new Quantity(this.gc.pointDensity, this.gc.uol));
  }

  convertFromFormat(oldFormat: Format, oldPaths: Path[]): Path[] {
    const newPaths = convertFormat(this, oldFormat, oldPaths);
    newPaths.forEach(path => {
      path.segments.forEach(segment => {
        segment.controls = [segment.first, segment.last];
      });
    });
    return newPaths;
  }

  importPathsFromFile(buffer: ArrayBuffer): Path[] {
    throw new Error("Unable to import paths directly in TrajGen format.");
  }

  importPDJDataFromFile(buffer: ArrayBuffer): Record<string, any> | undefined {
    return importPDJDataFromTextFile(buffer);
  }

  exportCode(): string {
    const { app } = getAppStores();
    if (app.paths.length === 0) return "ROUTINE = []\n";
    
    let rtn = "ROUTINE = [\n";

    // Loop through paths, then sequence all EndControls across all segments
    app.paths.forEach(path => {
      if (path.segments.length === 0) return;
      
      const controlsToExport: EndControl[] = [];
      // Always add the very first control
      controlsToExport.push(path.segments[0].first);
      
      // Then add the LAST control of every segment
      path.segments.forEach(seg => {
        controlsToExport.push(seg.last);
      });

      controlsToExport.forEach((last, index) => {
        // The first point is the start pose, not a move
        if (index === 0) return;

        const x = last.x.toUser().toFixed(2);
        const y = last.y.toUser().toFixed(2);
        const heading = last.heading.toUser().toFixed(0);
        const rev = last.reverse ? "True" : "False";
        const stop = last.stop ? "True" : "False";
        const delay = last.delay ?? 0.5;
        
        rtn += `    {"target": [${x}, ${y}, np.radians(${heading})], "reverse": ${rev}, "stop": ${stop}, "delay": ${delay}},\n`;
      });
    });

    rtn += "]\n";
    return rtn;
  }

  exportFile(): ArrayBufferView<ArrayBufferLike> {
    const { app } = getAppStores();
    let fileContent = this.exportCode() + "\n";
    fileContent += "#PATH.JERRYIO-DATA " + JSON.stringify(app.exportPDJData());
    return new TextEncoder().encode(fileContent);
  }
}
