import { makeAutoObservable, action } from "mobx";
import { Button } from "@mui/material";
import { enqueueSuccessSnackbar, enqueueErrorSnackbar } from "@src/app/Notice";
import { FieldImageSignatureAndOrigin, FieldImageOriginType, getDefaultBuiltInFieldImage } from "@core/Asset";
import { useCustomHotkeys, getEnableOnNonTextInputFieldsHotkeysOptions } from "@core/Hook";
import { getAppStores } from "@core/MainApp";
import { Logger } from "@core/Logger";
import { UnitOfLength } from "@core/Unit";
import { IS_MAC_OS, getMacHotKeyString, ValidateNumber } from "@core/Util";
import { Expose, Exclude, Type } from "class-transformer";
import { IsPositive, IsBoolean, ValidateNested, IsObject, IsIn } from "class-validator";
import { observer } from "mobx-react-lite";
import { GeneralConfig, initGeneralConfig } from "../Config";
import { Format } from "../Format";
import { PanelBox } from "@src/app/component.blocks/PanelBox";
import { getNamedCoordinateSystems } from "@src/core/CoordinateSystem";

interface FormatWithExportCode extends Format {
  exportCode(): string;
}

const logger = Logger("TrajGen Python Format");

const GeneralConfigPanel = observer((props: { config: GeneralConfigImpl }) => {
  const { config } = props;
  const { confirmation, ui } = getAppStores();
  const isUsingEditor = !confirmation.isOpen && !ui.isOpeningModal;

  const onCopyCode = action(() => {
    try {
      const code = config.format.exportCode();
      navigator.clipboard.writeText(code);
      enqueueSuccessSnackbar(logger, "Copied python block to clipboard!");
    } catch (e) {
      enqueueErrorSnackbar(logger, e);
    }
  });

  useCustomHotkeys("Shift+Mod+C", onCopyCode, getEnableOnNonTextInputFieldsHotkeysOptions(isUsingEditor));
  const hotkey = IS_MAC_OS ? getMacHotKeyString("Shift+Mod+C") : "Shift+Ctrl+C";

  return (
    <PanelBox marginTop="32px">
      <Button variant="contained" title={`Copy Generated Code (${hotkey})`} onClick={onCopyCode} fullWidth>
        Copy Code
      </Button>
    </PanelBox>
  );
});

export class GeneralConfigImpl implements GeneralConfig {
  @IsPositive() @Expose() robotWidth: number = 30;
  @IsPositive() @Expose() robotHeight: number = 30;
  @Exclude() readonly robotIsHolonomic = "force-holonomic";
  @IsBoolean() @Expose() showRobot: boolean = true;
  @ValidateNumber(num => num > 0 && num <= 1000) @Expose() uol: UnitOfLength = UnitOfLength.Inch;
  @IsPositive() @Expose() pointDensity: number = 2;
  @IsPositive() @Expose() controlMagnetDistance: number = 5;
  @Type(() => FieldImageSignatureAndOrigin)
  @ValidateNested() @IsObject() @Expose()
  fieldImage: FieldImageSignatureAndOrigin<FieldImageOriginType> = getDefaultBuiltInFieldImage().getSignatureAndOrigin();
  
  @IsIn(getNamedCoordinateSystems().map(s => s.name))
  @Expose()
  coordinateSystem: string = "VEX Gaming Positioning System";

  @Exclude()
  private format_: FormatWithExportCode;

  constructor(format: FormatWithExportCode) {
    this.format_ = format;
    makeAutoObservable(this);
    initGeneralConfig(this);
  }

  get format() { return this.format_; }
  getAdditionalConfigUI() { return <GeneralConfigPanel config={this} />; }
}
