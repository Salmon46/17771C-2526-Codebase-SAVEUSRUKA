import { makeAutoObservable } from "mobx";
import { Exclude } from "class-transformer";
import { EditableNumberRange } from "@core/Util";
import { BentRateApplicationDirection, Path } from "@core/Path";
import { PathConfig } from "../Config";
import { Format } from "../Format";
import { ComponentType } from "react";

export class PathConfigImpl implements PathConfig {
  @Exclude() speedLimit: EditableNumberRange = { minLimit: { value: 0, label: "0" }, maxLimit: { value: 1, label: "1" }, step: 1, from: 0, to: 1 };
  @Exclude() bentRateApplicableRange: EditableNumberRange = { minLimit: { value: 0, label: "0" }, maxLimit: { value: 1, label: "1" }, step: 1, from: 0, to: 1 };
  @Exclude() bentRateApplicationDirection = BentRateApplicationDirection.LowToHigh;
  @Exclude() readonly format: Format;
  
  @Exclude()
  public path!: Path;

  constructor(format: Format) {
    this.format = format;
    makeAutoObservable(this);
  }
}

export const PathConfigPanel = (): any => {
  return null;
};
